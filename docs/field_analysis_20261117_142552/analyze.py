"""Analyze two missions offline; preserve recorder and consumer observations separately."""
import bisect
from collections import Counter
import csv
from datetime import datetime
import json
from pathlib import Path
import re
from zoneinfo import ZoneInfo

import matplotlib
matplotlib.use('Agg')
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parent
ZONE = ZoneInfo('Asia/Shanghai')
R = json.loads((OUT / 'messages.json').read_text())
TF = [dict(t=x['t'], stamp_ns=t['stamp_ns']) for x in R['/tf']
      for t in x['transforms'] if (t['parent'], t['child']) == ('odom', 'veh')]
R['vehicle_tf'] = TF
TIMES = {k: [x['t'] for x in a] for k, a in R.items()}


def local(t):
    return datetime.fromtimestamp(t, ZONE).isoformat(timespec='milliseconds')


def latest(topic, t):
    i = bisect.bisect_right(TIMES[topic], t) - 1
    return R[topic][i] if i >= 0 else None


def quantiles(a):
    return {key: float(value) for key, value in zip(
        ['median', 'p95', 'max'], np.quantile(a, [.5, .95, 1]))} if len(a) else {}


def timing(topic):
    a = R[topic]
    gaps = np.diff([x['t'] for x in a])
    result = {'count': len(a), 'recorded_rate_hz': len(gaps) / (a[-1]['t'] - a[0]['t']),
              'receipt_gap_sec': quantiles(gaps), 'gaps_gt_1_sec': int(sum(gaps > 1))}
    if 'stamp_ns' in a[0]:
        result['receipt_scan_age_sec'] = quantiles([x['t'] - x['stamp_ns'] / 1e9 for x in a])
    return result


missions = []
for i, goal in enumerate(R['/move_base_simple/goal']):
    hi = next(x['t'] for x in R['/tracking/state']
              if x['t'] > goal['t'] and x['state'].startswith('REACHED'))
    lo = next(x['t'] for x in R['/chassis/state']
              if goal['t'] < x['t'] < hi and x['state'] == 'ACTIVE')
    missions.append({'index': i + 1, 'goal_time': local(goal['t']),
                     'goal_xy': [goal['x'], goal['y']], 'lo': lo, 'hi': hi,
                     'start': local(lo), 'end': local(hi), 'duration_sec': hi - lo})


def in_mission(t):
    return any(m['lo'] <= t < m['hi'] for m in missions)


def overlap(a, b, mission=None):
    windows = [mission] if mission else missions
    return sum(max(0, min(b, m['hi']) - max(a, m['lo'])) for m in windows)


warnings = []
for x in R['/rosout']:
    if x['node'] != 'local_planning' or 'stale input' not in x['text']:
        continue
    values = {k: float(v) for k, v in re.findall(r'(map|odom|TF)=([\d.]+)s', x['text'])}
    bags = {k: x['t'] - latest(topic, x['t'])['stamp_ns'] / 1e9 for k, topic in
            [('map', '/grid_cost_map/local_occupancy_grid_map'), ('odom', '/odom_by_imu_gnss')]}
    warnings.append({'t': x['t'], 'time': local(x['t']), 'consumer_ages': values,
                     'recorder_ages': bags,
                     'odom_consumer_minus_recorder_sec': values['odom'] - bags['odom']})

states = R['/tracking/state']
episodes = []
for i, x in enumerate(states):
    if not x['state'].startswith('BLOCKED') or (i and states[i - 1]['state'].startswith('BLOCKED')):
        continue
    j = i + 1
    while j < len(states) and states[j]['state'].startswith('BLOCKED'):
        j += 1
    end = states[j]['t'] if j < len(states) else states[-1]['t']
    if not overlap(x['t'], end):
        continue
    mission = next(m for m in missions if overlap(x['t'], end, m))
    t = max(x['t'], mission['lo'])
    # Select the last trajectory available at onset, allowing 10 ms receipt skew.
    path = latest('/local_planning/pdt_path_in_map', t + .01)
    map_msg = latest('/grid_cost_map/local_occupancy_grid_map', path['t'])
    odom = latest('/odom_by_imu_gnss', path['t'])
    tf = latest('vehicle_tf', path['t'])
    map_age = path['t'] - map_msg['stamp_ns'] / 1e9
    odom_age = path['t'] - odom['stamp_ns'] / 1e9
    tf_age = path['t'] - tf['stamp_ns'] / 1e9
    near_logs = [w for w in warnings if abs(w['t'] - path['t']) <= .04]
    cause = 'Trajectory invalid; exact consumer input unavailable'
    if 'odometry is stale' in x['state']:
        cause = 'Odometry timeout (controller reported)'
    elif 'TF is stale' in x['state']:
        cause = 'TF timeout (controller reported)'
    elif path['n'] == 0 and map_age > 1.0:
        cause = 'Local map timeout (empty trajectory + scan age > 1 s)'
    elif path['n'] == 0 and any(w['consumer_ages']['odom'] > .5 for w in near_logs):
        cause = 'Odometry timeout (local planner reported)'
    elif path['n'] == 0 and odom_age > .5:
        cause = 'Odometry timeout (empty trajectory + source age > 0.5 s)'
    episodes.append({
        'mission': mission['index'], 'start': local(t), 'end': local(min(end, mission['hi'])),
        'start_epoch': t, 'end_epoch': min(end, mission['hi']),
        'duration_sec': overlap(x['t'], end, mission), 'onset_cause': cause,
        'first_tracking_reason': x['state'], 'path_points': path['n'],
        'recorder_map_age_at_path_sec': map_age, 'recorder_odom_age_at_path_sec': odom_age,
        'recorder_tf_age_at_path_sec': tf_age,
        'command_before_block_mps': latest('/cmd_vel', t - .001)['v'],
        'nearest_local_warning': json.dumps(near_logs, ensure_ascii=False),
    })

with (OUT / 'stop_episodes.csv').open('w') as file:
    writer = csv.DictWriter(file, fieldnames=list(episodes[0]))
    writer.writeheader()
    writer.writerows(episodes)

for mission in missions:
    state_duration = Counter()
    for x, y in zip(states, states[1:]):
        state_duration[x['state']] += overlap(x['t'], y['t'], mission)
    mission.update(
        blocked_episode_count=sum(e['mission'] == mission['index'] for e in episodes),
        blocked_duration_sec=sum(e['duration_sec'] for e in episodes if e['mission'] == mission['index']),
        first_tracking_reason_counts=dict(Counter(e['first_tracking_reason'] for e in episodes
                                                 if e['mission'] == mission['index'])),
        tracking_state_duration_sec={k: v for k, v in state_duration.items() if v > 0},
    )

drivers = [x for x in R['/chassis/state'] if in_mission(x['t'])]
commands = [x for x in R['/cmd_vel'] if in_mission(x['t'])]
feedback = [x for x in R['/chassis/measured_twist'] if in_mission(x['t'])]
matches = {}
for upstream, downstream in [('/rslidar_points_fairy', '/all_lidars_preprocessed_ros'),
                            ('/all_lidars_preprocessed_ros', '/ndt_out/ndt_pose'),
                            ('/all_lidars_preprocessed_ros', '/grid_cost_map/local_occupancy_grid_map')]:
    lookup = {x['stamp_ns'] // 1000: x for x in R[upstream]}
    pairs = [(lookup[x['stamp_ns'] // 1000], x) for x in R[downstream]
             if x['stamp_ns'] // 1000 in lookup]
    delta = [b['t'] - a['t'] for a, b in pairs]
    matches[upstream + ' -> ' + downstream] = {
        'matched': len(pairs), 'downstream_total': len(R[downstream]),
        'recorded_receive_difference_sec': quantiles(delta),
        'negative_difference_count': sum(x < 0 for x in delta),
    }

metrics = []
source_log = OUT / 'raw_logs/lidar_preprocess_12861_1794896609163.log'
all_lo = min(a[0]['t'] for a in R.values() if a)
all_hi = max(a[-1]['t'] for a in R.values() if a)
for line in source_log.read_text().splitlines():
    stamp_match = re.search(r'\[(\d{10}\.\d+)\]', line)
    if not stamp_match or 'Preprocess timing' not in line:
        continue
    t = float(stamp_match[1])
    if not all_lo <= t <= all_hi:
        continue
    values = {k: float(v) for k, v in re.findall(
        r'(input_age|callback_gap|total|split|obstacle|ground|voxel|filters_wall|publish)=([-\d.]+)ms', line)}
    values.update(t=t, stamp=float(re.search(r'stamp=([\d.]+)', line)[1]))
    metrics.append(values)
(OUT / 'preprocess_metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
sampled_stamp_matches = {}
for topic in ['/all_lidars_preprocessed_ros', '/ndt_out/ndt_pose', '/grid_cost_map/local_occupancy_grid_map']:
    stamps = sorted(x['stamp_ns'] for x in R[topic])
    count = 0
    for x in metrics:
        ns = round(x['stamp'] * 1e9)
        i = bisect.bisect_left(stamps, ns)
        neighbors = stamps[max(0, i - 1):i + 1]
        if neighbors and min(abs(v - ns) for v in neighbors) <= 2000:
            count += 1
    sampled_stamp_matches[topic] = count

gate = json.loads((OUT / 'ins_gate_summary.json').read_text())
changes = gate['bit2_changes']
bad_heading = [{'start': local(x['t']), 'end': local(y['t']), 'lo': x['t'], 'hi': y['t'],
                'duration_sec': y['t'] - x['t']}
               for x, y in zip(changes, changes[1:]) if not x['ready']]
warnings_in_motion = [w for w in warnings if in_mission(w['t'])]
summary = {
    'bag': '/home/shelter/ros2_ws/bags/navigation_20261117_142552',
    'bag_start': local(min(a[0]['t'] for a in R.values() if a)),
    'bag_end': local(max(a[-1]['t'] for a in R.values() if a)),
    'missions': missions, 'total_motion_window_sec': sum(m['duration_sec'] for m in missions),
    'blocked_episode_count': len(episodes),
    'blocked_duration_sec': sum(e['duration_sec'] for e in episodes),
    'first_tracking_reason_counts': dict(Counter(e['first_tracking_reason'] for e in episodes)),
    'onset_classification_counts': dict(Counter(e['onset_cause'] for e in episodes)),
    'command_mean_mps': float(np.mean([x['v'] for x in commands])),
    'feedback_mean_mps': float(np.mean([x['v'] for x in feedback])),
    'command_max_mps': max(x['v'] for x in commands),
    'command_fraction_at_least_0_45': float(np.mean([x['v'] >= .45 for x in commands])),
    'driver_states_during_motion_windows': dict(Counter(x['state'] for x in drivers)),
    'waiting_input_reset_reasons': dict(Counter(x['last_input_reset_reason'] for x in drivers
                                              if x['state'] == 'WAITING_INPUTS')),
    'status_timeout_samples_all': [dict(time=local(x['t']), during_motion=in_mission(x['t']),
                                       age=x['status_age_sec'], interval=x['status_interval_sec'],
                                       max_interval=x['max_status_interval_sec'])
                                   for x in R['/chassis/state'] if x['state'] == 'STATUS_TIMEOUT'],
    'command_timeout_samples': sum(x['state'] == 'COMMAND_TIMEOUT' for x in R['/chassis/state']),
    'brake_timeout_samples': sum(x['state'] == 'BRAKE_TIMEOUT' for x in R['/chassis/state']),
    'topic_timing': {k: timing(k) for k in ['/cmd_vel', '/brake', '/chassis/measured_twist',
        '/rslidar_points_fairy', '/all_lidars_preprocessed_ros', '/ndt_out/ndt_pose',
        '/grid_cost_map/local_occupancy_grid_map', '/odom_by_imu_gnss']},
    'matched_stage_delays': matches,
    'local_planner_warning_count_during_motion': len(warnings_in_motion),
    'consumer_odom_lag_over_recorder_sec': quantiles([w['odom_consumer_minus_recorder_sec']
                                                    for w in warnings_in_motion]),
    'warnings_consumer_odom_older_than_recorder_by_0_15_sec': sum(
        w['odom_consumer_minus_recorder_sec'] > .15 for w in warnings_in_motion),
    'heading_bit_false_intervals': bad_heading,
    'heading_bit_false_total_sec': sum(x['duration_sec'] for x in bad_heading),
    'preprocess_sampled_log_count': len(metrics),
    'preprocess_sampled_metrics_ms': {k: quantiles([x[k] for x in metrics])
                                     for k in ['input_age', 'callback_gap', 'total', 'publish']},
    'preprocess_sampled_stamps_found_downstream': sampled_stamp_matches,
    'limitations': [
        'Recorder receipt time is not each consumer callback time. Consumer freshness warnings are retained separately.',
        'Large point clouds recorded best-effort can be absent from bag. Counts do not establish physical LiDAR frame loss.',
        'ROS logs instrument preprocessing only once per second; they do not measure every frame.',
        'Unclassified trajectory failures lack exact per-cycle consumer freshness telemetry; do not force all into map timeout.',
        'Stage receive differences include transport, recorder scheduling and processing; they are not direct CPU timings.',
        'No CPU/network/UDP-loss telemetry was recorded; exact middleware or resource bottleneck remains unproven.',
    ],
}
(OUT / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
(OUT / 'consumer_freshness_warnings.json').write_text(json.dumps(warnings, indent=2) + '\n')


def plot(start, end, filename, title):
    grid = np.arange(start, end, .025)
    dates = [datetime.fromtimestamp(t, ZONE) for t in grid]
    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True,
                            gridspec_kw={'height_ratios': [2, 1.4, 1.4, 1]})
    for ax in axes:
        ax.grid(alpha=.2)
        for e in episodes:
            if e['start_epoch'] < end and e['end_epoch'] > start:
                ax.axvspan(datetime.fromtimestamp(max(start, e['start_epoch']), ZONE),
                           datetime.fromtimestamp(min(end, e['end_epoch']), ZONE),
                           color='#fecaca', alpha=.6, lw=0)
    for topic, color, label in [('/cmd_vel', '#2563eb', 'Command'),
                                ('/chassis/measured_twist', '#111827', 'Chassis feedback')]:
        a = [x for x in R[topic] if start <= x['t'] <= end]
        axes[0].step([datetime.fromtimestamp(x['t'], ZONE) for x in a], [x['v'] for x in a],
                     where='post', color=color, label=label, lw=1)
    axes[0].set_title(title + '\nRed shading: controller BLOCKED', loc='left')
    axes[0].set_ylabel('Speed (m/s)')
    axes[0].set_ylim(-.04, .56)
    axes[0].legend(loc='upper right')
    for topic, color, label in [('/grid_cost_map/local_occupancy_grid_map', '#c2410c', 'Map age'),
                                ('vehicle_tf', '#7c3aed', 'TF age')]:
        ages = [t - latest(topic, t)['stamp_ns'] / 1e9 for t in grid]
        axes[1].plot(dates, ages, color=color, label=label, lw=.9)
    axes[1].axhline(1, color='#c2410c', ls='--', lw=1, label='Map limit 1.0 s')
    axes[1].axhline(1.5, color='#7c3aed', ls='--', lw=1, label='TF limit 1.5 s')
    axes[1].set_ylabel('Recorded age (s)')
    axes[1].legend(loc='upper right', ncol=2, fontsize=8)
    axes[2].plot(dates, [t - latest('/odom_by_imu_gnss', t)['stamp_ns'] / 1e9 for t in grid],
                 color='#0284c7', label='Odometry age at recorder', lw=1)
    w = [x for x in warnings if start <= x['t'] <= end]
    axes[2].scatter([datetime.fromtimestamp(x['t'], ZONE) for x in w],
                    [x['consumer_ages']['odom'] for x in w], color='#dc2626', s=15,
                    label='Odometry age reported by local planner', zorder=5)
    axes[2].axhline(.5, color='#dc2626', ls='--', lw=1, label='Odom limit 0.5 s')
    for x in bad_heading:
        if x['lo'] < end and x['hi'] > start:
            axes[2].axvspan(datetime.fromtimestamp(max(start, x['lo']), ZONE),
                            datetime.fromtimestamp(min(end, x['hi']), ZONE), color='#fde68a', alpha=.7)
    axes[2].set_ylabel('Odometry age (s)')
    axes[2].legend(loc='upper right', fontsize=8)
    codes = {'ACTIVE': 0, 'PARKED': 1, 'WAITING_INPUTS': 2, 'STATUS_TIMEOUT': 3}
    a = [x for x in R['/chassis/state'] if start <= x['t'] <= end]
    axes[3].step([datetime.fromtimestamp(x['t'], ZONE) for x in a],
                 [codes.get(x['state'], 4) for x in a], where='post', color='#0369a1', lw=1)
    axes[3].set_yticks([0, 1, 2, 3], ['ACTIVE', 'PARKED', 'WAIT INPUT', 'STATUS TIMEOUT'], fontsize=8)
    axes[3].set_ylim(-.4, 3.4)
    axes[3].xaxis.set_major_formatter(mdates.DateFormatter('%H:%M:%S', tz=ZONE))
    axes[3].xaxis.set_major_locator(mdates.AutoDateLocator(minticks=6, maxticks=12))
    axes[3].set_xlabel('Beijing time, 2026-11-17 (UTC+08:00)')
    axes[3].set_xlim(datetime.fromtimestamp(start, ZONE), datetime.fromtimestamp(end, ZONE))
    fig.tight_layout()
    fig.savefig(OUT / filename, dpi=150)
    plt.close(fig)


for m in missions:
    plot(m['lo'], m['hi'], f'mission_{m["index"]}.png', f'Navigation mission {m["index"]}')
plot(1794896798, 1794896804.5, 'map_timeout_example.png', 'Map delivery gap triggers a stop')
plot(1794896938, 1794896950, 'odometry_lag_example.png', 'Fresh odometry at recorder can coexist with stale consumer input')
assert abs(sum(e['duration_sec'] for e in episodes) - sum(m['blocked_duration_sec'] for m in missions)) < 1e-6
assert len(R['/cmd_vel']) == 5871 and len(R['/tracking/state']) == 5872
print(json.dumps({k: summary[k] for k in ['missions', 'blocked_episode_count', 'blocked_duration_sec',
    'first_tracking_reason_counts', 'onset_classification_counts', 'command_mean_mps',
    'feedback_mean_mps', 'waiting_input_reset_reasons', 'consumer_odom_lag_over_recorder_sec',
    'heading_bit_false_total_sec']}, indent=2, ensure_ascii=False))
