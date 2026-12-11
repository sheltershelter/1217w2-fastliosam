import json
from pathlib import Path
import numpy as np
OUT=Path(__file__).parent
report={'planner':{},'maps':{},'limits':['Open-loop recorded motion and maps. Candidate path offsets are relative to the clipped reference line, not closed-loop tracking errors.','Map replay uses recorded preprocessed clouds. Recorded geometry threshold sweeps do not recompute geometry or inflation.','Concurrent independent replay processes may affect scheduling. Latency values from original bag are analyzed separately.']}
for name in ['baseline','offset_09','unknown_weight_02','unknown_speed_08_diagnostic']:
 p=OUT/(name+'.json')
 if not p.exists():continue
 d=json.loads(p.read_text())
 drive=lambda t:t is not None and 1.2<=t<57.98 and not 24.9<=t<=25.5
 valid=[v for t,empty,v in d['events']['profiled'] if drive(t) and not empty]
 offsets=[(t,round(v/.4)*.4) for t,v in d['events']['offsets'] if t is not None and 27.79<=t<=58.09]
 report['planner'][name]=dict(overrides=d['overrides'],bag_returncode=d['bag_returncode'],planner_returncode=d['planner_returncode'],empty=d['metrics']['profiled_empty']['driving'],valid_frames=len(valid),speed_p10_p50_p90=np.percentile(valid,[10,50,90]).tolist(),speed_max=max(valid),speed_030_fraction=sum(round(v,2)==.3 for v in valid)/len(valid),
 offset_frames=len(offsets),offset_switches=sum(a[1]!=b[1] for a,b in zip(offsets,offsets[1:])),abs_offset_mean=float(np.mean([abs(v) for t,v in offsets])),zero_offset_fraction=float(np.mean([abs(v)<.01 for t,v in offsets])),max_abs_offset=max(abs(v) for t,v in offsets))
for name in ['map_baseline','map_temporal8','map_temporal12','map_baseline_repeat']:
 p=OUT/(name+'.json')
 if not p.exists():continue
 d=json.loads(p.read_text());summary={}
 if 'rows' not in d:
  report['maps'][name]=d
  continue
 for label,lo,hi in [('drive',1.2,57.98),('window26_29',26,29)]:
  rows=[r for r in d['rows'] if lo<=r['t']<hi]
  if not rows:continue
  summary[label]=dict(frames=len(rows),**{zone:dict(unknown_mean=float(np.mean([r[zone]['unknown'] for r in rows])),unknown_zero_frames=sum(r[zone]['unknown']==0 for r in rows),hard_mean=float(np.mean([r[zone]['hard'] for r in rows]))) for zone in ['front','near','footprint']})
 report['maps'][name]=dict(window=d['window'],bag_returncode=d['bag_returncode'],map_returncode=d['map_returncode'],frames=len(d['rows']),summary=summary)
base_file=OUT/'map_baseline.json'
temporal_file=OUT/'map_temporal8.json'
if base_file.exists() and temporal_file.exists():
 base={r['stamp_ns']:r for r in json.loads(base_file.read_text())['rows']}
 temporal={r['stamp_ns']:r for r in json.loads(temporal_file.read_text())['rows']}
 common=sorted(set(base)&set(temporal))
 report['matched_map_comparison']={}
 for label,lo,hi in [('drive',1.2,57.98),('window26_29',26,29)]:
  keys=[k for k in common if lo<=base[k]['t']<hi]
  report['matched_map_comparison'][label]=dict(frames=len(keys))
  for zone in ['front','near','footprint']:
   report['matched_map_comparison'][label][zone]={name:dict(
    unknown_mean=float(np.mean([index[k][zone]['unknown'] for k in keys])),
    unknown_zero_frames=sum(index[k][zone]['unknown']==0 for k in keys),
    hard_mean=float(np.mean([index[k][zone]['hard'] for k in keys])))
    for name,index in [('baseline',base),('temporal8',temporal)]}
report['map_replay_notes']=['Global map initialized before playback for baseline, temporal8 and baseline_repeat.',
 'map_initialization_incomplete is excluded because global initialization consumed the initial segment.',
 'map_baseline returned SIGSEGV after SIGINT at the end of playback. This is a separate unlocalized shutdown failure.',
 'The footprint statistic is a rectangular region x in [-0.45,0.65], abs(y)<=0.30, not the exact three-circle collision union.',
 '12 seconds was rejected by source parameter-range review and was not executed.']
(OUT/'summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
