"""Read-only analysis of archived field logs; no ROS or hardware connection."""
import bisect
from datetime import datetime
import json
from pathlib import Path
import re
import statistics
from zoneinfo import ZoneInfo

root = Path('/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs')
out = Path(__file__).resolve().parent
zone = ZoneInfo('Asia/Shanghai')
lo, hi = 1794822157.0, 1794822182.0

def local(t):
    return datetime.fromtimestamp(t, zone).isoformat(timespec='milliseconds')

ndt = []
for line_num, line in enumerate((root/'ndt_localizer.log').read_text().splitlines(), 1):
    match = re.search(r'\[(\d+\.\d+)\]', line)
    if match and '[3] pointsCurrentCallback' in line:
        ndt.append({'t': float(match[1]), 'line': line_num})
assert len(ndt) >= 2
ndt_times = [r['t'] for r in ndt]
commands = []
for line_num, line in enumerate((root/'controller.log').read_text().splitlines(), 1):
    match = re.search(r'\[(\d+\.\d+)\].*cmd_v = ([\-\d.]+) ; cmd_w = ([\-\d.]+)', line)
    if match:
        t, v, w = map(float, match.groups())
        commands.append({'t': t, 'v': v, 'w': w, 'line': line_num})

def stats(rows):
    gaps = [b['t']-a['t'] for a,b in zip(rows,rows[1:])]
    return {'count': len(rows), 'first': local(rows[0]['t']), 'last': local(rows[-1]['t']),
            'rate_hz': (len(rows)-1)/(rows[-1]['t']-rows[0]['t']),
            'median_entry_gap_sec': statistics.median(gaps), 'max_entry_gap_sec': max(gaps),
            'gaps_ge_0_8_sec': sum(gap >= .8 for gap in gaps)}

result = {'evidence_kind': 'Archived field logs; NDT callback ENTRY timestamps, not completion times',
          'window_start': local(lo), 'window_end': local(hi),
          'whole_log_ndt': stats(ndt),
          'drive_window_ndt': stats([r for r in ndt if lo <= r['t'] <= hi]),
          'stale_events': []}
for line_num, line in enumerate((root/'local_planning.log').read_text().splitlines(), 1):
    match = re.search(r'\[(\d+\.\d+)\].*stale input: map=([\d.]+)s odom=([\d.]+)s TF=([\d.]+)s', line)
    if not match:
        continue
    t, map_age, odom_age, tf_age = map(float, match.groups())
    if not lo <= t <= hi:
        continue
    j = bisect.bisect_right(ndt_times, t)
    before, after = ndt[j-1], ndt[j]
    result['stale_events'].append({
        'time': local(t), 'local_planning_line': line_num,
        'map_age_sec': map_age, 'odom_age_sec': odom_age, 'tf_age_sec': tf_age,
        'inferred_last_scan_stamp_approx': local(t-map_age),
        'last_ndt_entry': local(before['t']), 'last_ndt_entry_line': before['line'],
        'next_ndt_entry': local(after['t']), 'next_ndt_entry_line': after['line'],
        'nearby_velocity_log_samples': [dict(time=local(r['t']), linear=r['v'], angular=r['w'], line=r['line'])
                                        for r in commands if t-.3 <= r['t'] <= t+.7]})
assert len(result['stale_events']) == 6
assert all(r['tf_age_sec'] == r['map_age_sec'] and r['odom_age_sec'] < .05
           for r in result['stale_events'])
(out/'results.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k != 'stale_events'}, ensure_ascii=False, indent=2))
print('Aligned stale events:',len(result['stale_events']))
print('All six: map age == TF age, odometry age < 50 ms.')
