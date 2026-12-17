from data import *
from scipy.spatial.transform import Rotation
import json
k='1608'
d=json.load(open('direct_check.json'))
tr={}
for rx,n,m in read(k,'/tf'):
 for v in m.transforms:
  a=v.transform.translation;q=v.transform.rotation
  tr[stamp(v)]=(np.array([a.x,a.y]),Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()[:2,:2])
def repeat(times):
 return next((t for i,t in enumerate(times) if i>=2 and t-times[i-2]<=500000000),None)
m=next(read(k,grid))[2]
a=np.array(m.data).reshape(m.info.height,m.info.width)
for key,r in d.items():
 y,x=divmod(int(key),m.info.width//5)
 r['static_max']=int(a[y*5:y*5+5,x*5:x*5+5].max())
 r['alert']=repeat([v[0] for v in r['far']])
 r['entry']=[];r['near']=[]
for _,_,m in read(k,local):
 t=stamp(m)
 if t not in tr:continue
 pos,rot=tr[t]
 hard=(np.argwhere(np.array(m.data).reshape(100,100)>=99)[:,::-1]*.3-14.85)@rot.T+pos
 for key,r in d.items():
  xy=np.array(r['xy'])
  if t<r['alert'] or np.max(abs((xy-pos)@np.linalg.inv(rot.T)))>=15:continue
  r['entry'].append(t)
  if (np.max(abs(hard-xy),axis=1)<.5).any():r['near'].append(t)
for key,r in d.items():
 for field in ['entry','near']:
  tt=r.pop(field)
  r[field+'_first_s']=round((tt[0]-r['alert'])*1e-9,2) if tt else None
  r[field+'_sustained_s']=round((repeat(tt)-r['alert'])*1e-9,2) if repeat(tt) else None
 print(key,r['static_max'],round(next(v[-1] for v in r['far'] if v[0]==r['alert']),2),r['entry_first_s'],r['near_first_s'],r['near_sustained_s'])
Path('lead.json').write_text(json.dumps(d,indent=2))
