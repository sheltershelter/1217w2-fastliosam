from evaluate import *
from static import estimate
from hashlib import sha256
import yaml
rows={r['case']:r for r in csv.DictReader((o/'metrics.csv').open())}
table=[];outputs=[]
for n in cases:
 r=rows[n];f=loc(n);k=key(f);x=tr(f if n in ['ref','B'] else w/n)
 label={'ref':'A 原图','A':'A 复跑','Dcheck':'D+ 诊断'}.get(n,n)
 values=[r[c] for c in ['pitch0_deg','roll0_deg','tilt_deg','rmse_m','p95_m','max_m','late_common_rmse_m','detrended_rmse_m']]
 table.append('|'+label+'|'+'|'.join('%.3f'%float(v) for v in values)+'|')
 outputs.append([label,len(x),len(k),len((f/'global.pcd').read_bytes()),sha256((f/'global.pcd').read_bytes()).hexdigest()])
 if n not in ('ref','B'):
  assert len(x)==6749
  log=(w/n/'run.log').read_text()
  assert 'Dynamic filter:' in log and log.count('No IMU for lidar scan:')==1
  for fn in ['run.log','filter.csv','trajectory_map.csv']:
   shutil.copy(w/n/fn,o/'evidence'/(n+'_'+fn))
  shutil.copy(f/'keyframe_pose.txt',o/'evidence'/(n+'_keyframe_pose.txt'))
assert outputs[2][-1]==yaml.safe_load((o/'B/georeference.yaml').read_text())['map_sha256']
with (o/'maps.csv').open('w') as f:
 c=csv.writer(f);c.writerow(['case','frames','keyframes','bytes','sha256']);c.writerows(outputs)
(o/'table.md').write_text('\n'.join(table)+'\n')
print(*table,sep='\n')
