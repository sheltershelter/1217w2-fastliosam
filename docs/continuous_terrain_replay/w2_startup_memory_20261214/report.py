"""Summarize only complete paired replays and preserve individual unknown-cell lookups."""
from inspect_maps import *
import json,re
report={}
orig={ns(m):np.array(m.data).reshape(100,100) for m in messages('/grid_cost_map/local_occupancy_grid_map',OccupancyGrid)}
orig=np.stack([orig[s] for s in ts])
assert len(ts)==636 and len(bytime)==636
for group,a,b in [('recorded_installed',orig,maps[:,0,0]),('installed_source',maps[:,0,0],maps[:,1,0]),
                  ('source_gated',maps[:,1,0],maps[:,2,0]),('raw_source_gated',maps[:,1,1],maps[:,2,1])]:
 diff=b!=a
 report[group]=dict(frames=len(a),changes=int(diff.sum()),startup=int(diff[:3].sum()),after=int(diff[3:].sum()),
     high_changed=int((diff&(a>50)).sum()),hard_mask_changes=int(((a>=99)!=(b>=99)).sum()))
 if 'gated' in group:
  assert np.all((a[3:][diff[3:]]==-1)&(b[3:][diff[3:]]>=0)&(b[3:][diff[3:]]<=50))
  assert not np.any(diff&(a>50))
for name in ['installed','source','gated']:
 log=(H/(name+'.log')).read_text()
 obs=re.findall(r'pending=(\d+) moving=(\d+) released_dynamic=(\d+) released_reobserved=(\d+)(?: sparse=(\d+))?',log)
 assert len(obs)==636
 report[name]=dict(final_pending=int(obs[-1][0]),**{k:sum(int(x or 0) for x in nums) for k,nums in zip(['moving','early','reobserved','sparse'],list(zip(*obs))[1:])})
report['startup']=[r for r in (H/'gated.log').read_text().splitlines() if 'Startup ' in r]
fault=np.load(H/'fault.npz')['maps']
report['empty_ground']=dict(frames=len(fault),hard_mask_changes=int(((fault[:,1]>=99)!=(fault[:,2]>=99)).sum()),
   events=[r for r in (H/'fault_gated.log').read_text().splitlines() if 'Startup ' in r])
for name in ['history','history_gate']:
 old=json.load((H/name/'paired.json').open())
 frames=old['frames']
 assert len(frames)==1441
 report[name]=dict(frames=len(frames),changed_frames=sum(f['changes']>0 for f in frames),
   changed_nearby=sum(f['changed_disk'] for f in frames),changed_after_first_two=sum(f['changes'] for f in frames[2:]),
   **{k:old[k] for k in ['previous_totals','motion_totals','motion_metrics']})
 if name=='history_gate':report[name]['events']=[r for r in (H/name/'motion.log').read_text().splitlines() if 'Startup ' in r]
contacts=read(v/'all323.csv')
for row in contacts:
 i=bytime[row['stamp']]; y,x=int(row['row']),int(row['col'])
 for k,n in enumerate(('installed','source','gated')):
  row[n+'_raw'],row[n+'_inflated']=maps[i,k,::-1,y,x]
 assert row['source_raw']==-1
write('contacts.csv',contacts)
first=read(v/'first170.csv')
remain={r['id'] for r in first if maps[bytime[r['stamp']],2,1,int(r['row']),int(r['col'])]<0}
report['unknown']=dict(frozen_paths=len(set(r['id'] for r in first)),first_still_unknown=len(remain),
    B_paths=sum(int(r['path_count']) for r in contacts if r['letter']=='B' and r['gated_raw']==-1),
    raw_restored=sum(int(r['gated_raw']>=0) for r in contacts))
rows=read(here/'comparison.csv')
for name,group in [('native',read(here/'native_limits.csv')),('scenes',rows),('solved',[x for x in rows if x['gated']=='normal'])]:
 report[name]=dict(count=len(group),cap_changed=sum(x['cap0']!=x['cap1'] for x in group),
                   original_040=sum(x['cap0']=='0.4' for x in group))
report['solved'].update(score_changed=sum(float(x['score_delta'] or 0)>1e-6 for x in rows),
    score_path_changed=sum(int(x['score_path_change']) for x in rows),
    gate_path_changed=sum(int(x['gate_path_change']) for x in rows),
    first_speed_capped_diff=sum(float(x['cap_delta'] or 0)>1e-6 for x in rows))
assert len(rows)==405
assert all(r['recorded_solver']==r['source']==r['gated']==r['score_only'] for r in rows)
(here/'results.json').write_text(json.dumps(report,indent=2)+'\n')
