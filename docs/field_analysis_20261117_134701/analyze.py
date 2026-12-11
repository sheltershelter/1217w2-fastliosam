"""Align an offline navigation bag and generate evidence tables/figures."""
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
R = json.loads((OUT/'messages.json').read_text())
TIMES = {k:[x['t'] for x in a] for k,a in R.items()}


def local(t):
    return datetime.fromtimestamp(t, ZONE).isoformat(timespec='milliseconds')


def latest(topic,t):
    i=bisect.bisect_right(TIMES[topic],t)-1
    return R[topic][i] if i>=0 else None


def stats(a):
    t=np.array([x['t'] for x in a]); gaps=np.diff(t)
    result={'count':len(a),'rate_hz':len(gaps)/(t[-1]-t[0]),
            'median_gap_sec':float(np.median(gaps)), 'p95_gap_sec':float(np.quantile(gaps,.95)),
            'max_gap_sec':float(max(gaps)), 'gaps_gt_1_sec':int(sum(gaps>1))}
    if 'stamp_ns' in a[0]:
        ages=np.array([x['t']-x['stamp_ns']/1e9 for x in a])
        result.update(median_receive_age_sec=float(np.median(ages)),
                      p95_receive_age_sec=float(np.quantile(ages,.95)),
                      max_receive_age_sec=float(max(ages)))
    return result


lo=next(x['t'] for x in R['/chassis/state'] if x['state']=='ACTIVE')
hi=next(x['t'] for x in R['/tracking/state'] if x['state'].startswith('REACHED'))
all_lo=min(a[0]['t'] for a in R.values() if a)
all_hi=max(a[-1]['t'] for a in R.values() if a)

episodes=[]
states=R['/tracking/state']
for i,x in enumerate(states):
    if not x['state'].startswith('BLOCKED') or (i and states[i-1]['state'].startswith('BLOCKED')):
        continue
    j=i+1
    while j<len(states) and states[j]['state'].startswith('BLOCKED'):
        j+=1
    end=states[j]['t'] if j<len(states) else states[-1]['t']
    if x['t']>=hi or end<=lo:
        continue
    t=x['t']
    empties=[p for p in R['/local_planning/pdt_path_in_map']
             if t-.15<=p['t']<=t+.03 and p['n']==0]
    path=min(empties,key=lambda p:abs(p['t']-t)) if empties else latest('/local_planning/pdt_path_in_map',t)
    map_msg=latest('/grid_cost_map/local_occupancy_grid_map',path['t'])
    tf=latest('/tf',path['t'])['transforms'][0]
    map_age=path['t']-map_msg['stamp_ns']/1e9
    tf_age=path['t']-tf['stamp_ns']/1e9
    logs=[z for z in R['/rosout'] if z['node']=='local_planning' and t-.2<=z['t']<=t+.03]
    stale=[z for z in logs if 'stale input' in z['text']]
    if x['state'].endswith('TF is stale'):
        cause='TF timeout'
    elif path['n']==0 and (map_age>1.0 or any(
            float(re.search(r'map=([\d.]+)',z['text'])[1])>1 for z in stale)):
        cause='Local map timeout'
    elif any('Replan Failed' in z['text'] for z in logs):
        cause='Planner failed / blocked candidates'
    else:
        cause='Unresolved'
    cmd=latest('/cmd_vel',t-.001)
    episodes.append({'start':local(t),'end':local(end),'start_epoch':t,'end_epoch':end,
                     'duration_sec':end-t, 'onset_cause':cause,
                     'first_tracking_reason':x['state'],'path_points':path['n'],
                     'map_age_at_path_sec':map_age,'tf_age_at_path_sec':tf_age,
                     'previous_command_mps':cmd['v'],
                     'local_log':' | '.join(z['text'] for z in logs)})

with (OUT/'stop_episodes.csv').open('w') as f:
    writer=csv.DictWriter(f,fieldnames=list(episodes[0])); writer.writeheader();writer.writerows(episodes)

duration_by_state=Counter()
for x,y in zip(states,states[1:]):
    overlap=max(0,min(hi,y['t'])-max(lo,x['t']))
    duration_by_state[x['state']]+=overlap

driver=[x for x in R['/chassis/state'] if lo<=x['t']<hi]
cmds=[x for x in R['/cmd_vel'] if lo<=x['t']<hi]
measured=[x for x in R['/chassis/measured_twist'] if lo<=x['t']<hi]
matches={}
for a,b in [('/rslidar_points_fairy','/all_lidars_preprocessed_ros'),
            ('/all_lidars_preprocessed_ros','/ndt_out/ndt_pose'),
            ('/all_lidars_preprocessed_ros','/grid_cost_map/local_occupancy_grid_map')]:
    # PCL round-trip truncates timestamps to microseconds.
    upstream={x['stamp_ns']//1000:x for x in R[a]}
    pairs=[(upstream[x['stamp_ns']//1000],x) for x in R[b] if x['stamp_ns']//1000 in upstream]
    delays=[y['t']-x['t'] for x,y in pairs]
    matches[a+' -> '+b]={'matched':len(pairs),'downstream_count':len(R[b]),
                        'median_recorded_stage_delay_sec':float(np.median(delays)),
                        'p95_recorded_stage_delay_sec':float(np.quantile(delays,.95)),
                        'max_recorded_stage_delay_sec':float(max(delays))}

stop_counts=Counter(x['onset_cause'] for x in episodes)
summary={
    'bag_start':local(all_lo),'bag_end':local(all_hi),'bag_duration_sec':all_hi-all_lo,
    'driving_start':local(lo),'driving_end':local(hi),'driving_duration_sec':hi-lo,
    'stop_episode_count':len(episodes),'stop_onset_causes':dict(stop_counts),
    'blocked_duration_sec':sum(x['duration_sec'] for x in episodes),
    'tracking_state_duration_sec':dict(duration_by_state),
    'driving_command_mean_mps':float(np.mean([x['v'] for x in cmds])),
    'driving_feedback_mean_mps':float(np.mean([x['v'] for x in measured])),
    'driving_command_fraction_ge_0_45':float(np.mean([x['v']>=.45 for x in cmds])),
    'driving_command_max_mps':max(x['v'] for x in cmds),
    'driver_status_counts_during_drive':dict(Counter(x['state'] for x in driver)),
    'waiting_inputs_reset_reasons':dict(Counter(x['last_input_reset_reason'] for x in driver if x['state']=='WAITING_INPUTS')),
    'driver_status_timeout_samples':[dict(time=local(x['t']),age=x['status_age_sec'],
                                         interval=x['status_interval_sec'],max_interval=x['max_status_interval_sec'])
                                     for x in driver if x['state']=='STATUS_TIMEOUT'],
    'driver_command_timeout_count':sum('COMMAND_TIMEOUT' in x['state'] for x in driver),
    'driver_brake_timeout_count':sum('BRAKE_TIMEOUT' in x['state'] for x in driver),
    'topic_timing':{k:stats(R[k]) for k in ('/cmd_vel','/brake','/chassis/measured_twist',
        '/rslidar_points_fairy','/all_lidars_preprocessed_ros','/ndt_out/ndt_pose',
        '/grid_cost_map/local_occupancy_grid_map','/odom_by_imu_gnss')},
    'matched_stage_delays':matches,
    'recording_limitations':[
        'Raw cloud is recorded best-effort. Many preprocessed clouds have no matching raw cloud in bag; raw receive gaps do not establish physical LiDAR frame loss.',
        'Times are recorder receipt times and message header times, not instrumented CPU execution intervals.',
        'Planner failure establishes that no candidate passed its checks, not whether the physical obstacle was real.',
    ]}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')


def plot_window(start,end,path,title):
    grid=np.arange(start,end,.02)
    dates=[datetime.fromtimestamp(t,ZONE) for t in grid]
    def held(topic,key):
        return np.array([latest(topic,t)[key] for t in grid])
    map_ages=grid-held('/grid_cost_map/local_occupancy_grid_map','stamp_ns')/1e9
    tf_ages=np.array([t-latest('/tf',t)['transforms'][0]['stamp_ns']/1e9 for t in grid])
    fig,axes=plt.subplots(3,1,figsize=(14,8),sharex=True,gridspec_kw={'height_ratios':[2,1.5,1]})
    for ax in axes:
        for e in episodes:
            if e['start_epoch']<end and e['end_epoch']>start:
                ax.axvspan(datetime.fromtimestamp(max(start,e['start_epoch']),ZONE),
                           datetime.fromtimestamp(min(end,e['end_epoch']),ZONE),color='#f4b8b8',alpha=.5,lw=0)
        ax.grid(alpha=.2)
    for topic,key,label,color in [('/cmd_vel','v','Command','#2563eb'),
                                ('/chassis/measured_twist','v','Chassis feedback','#111827')]:
        a=[x for x in R[topic] if start<=x['t']<=end]
        axes[0].plot([datetime.fromtimestamp(x['t'],ZONE) for x in a],[x[key] for x in a],
                     label=label,color=color,lw=1.2,drawstyle='steps-post')
    axes[0].set_ylabel('Forward speed (m/s)');axes[0].set_ylim(-.05,.57);axes[0].legend(loc='upper right')
    axes[0].set_title(title+'\nRed shading: controller BLOCKED',loc='left',fontsize=12)
    axes[1].plot(dates,map_ages,label='Local map age',color='#c2410c',lw=1)
    axes[1].plot(dates,tf_ages,label='Localization TF age',color='#7c3aed',lw=1,alpha=.8)
    axes[1].axhline(1,color='#c2410c',ls='--',lw=1,label='Map timeout = 1.0 s')
    axes[1].axhline(1.5,color='#7c3aed',ls='--',lw=1,label='TF timeout = 1.5 s')
    axes[1].set_ylabel('Age since scan (s)');axes[1].legend(loc='upper right',ncol=2,fontsize=8)
    codes={'ACTIVE':0,'ACTIVE_LIMITED':0,'PARKED':1,'WAITING_INPUTS':2,'STATUS_TIMEOUT':3}
    a=[x for x in R['/chassis/state'] if start<=x['t']<=end]
    axes[2].step([datetime.fromtimestamp(x['t'],ZONE) for x in a],
                 [codes.get(x['state'],4) for x in a],where='post',color='#0369a1',lw=1)
    axes[2].set_yticks([0,1,2,3],['ACTIVE','PARKED','WAIT INPUT','STATUS TIMEOUT'],fontsize=8)
    axes[2].set_ylim(-.4,3.4);axes[2].set_xlabel('Beijing time (2026-11-17, UTC+08:00)')
    axes[2].xaxis.set_major_formatter(mdates.DateFormatter('%H:%M:%S',tz=ZONE))
    axes[2].xaxis.set_major_locator(mdates.AutoDateLocator(minticks=6,maxticks=12))
    axes[2].set_xlim(datetime.fromtimestamp(start,ZONE),datetime.fromtimestamp(end,ZONE))
    fig.tight_layout();fig.savefig(OUT/path,dpi=160);plt.close(fig)


plot_window(lo,hi,'overview.png','Navigation trial: repeated stop-and-restart cycles')
plot_window(1794894489.5,1794894497.0,'stop_example.png','Example: a 100 ms planner interruption triggers braking and a slow restart')
assert len(episodes)==47
assert not stop_counts['Unresolved'], stop_counts
assert summary['topic_timing']['/cmd_vel']['max_gap_sec']<.25
print(json.dumps({k:summary[k] for k in ['driving_duration_sec','stop_episode_count','stop_onset_causes',
    'blocked_duration_sec','driving_command_mean_mps','driving_feedback_mean_mps',
    'driving_command_fraction_ge_0_45','driver_status_counts_during_drive','waiting_inputs_reset_reasons']},indent=2))
