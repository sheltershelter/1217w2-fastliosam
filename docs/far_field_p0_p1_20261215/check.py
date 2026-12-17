from p0 import *
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
k='1608'
tr={}
for rx,n,m in read(k,'/tf'):
 for v in m.transforms:
  a=v.transform.translation;q=v.transform.rotation
  tr[stamp(v)]=(np.array([a.x,a.y,a.z]),Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix())
d=np.genfromtxt(k+'_comparison.csv',delimiter=',',names=True)
results={}
targets=[]
for j,st,rt,nt,lead in json.load(open('1608_forward_checks.json')):
 if st or not rt:continue
 b=d[(d['id']==j)&(d['strip']==1)&(d['risk']==1)]
 xy=np.array([b['x'][0],b['y'][0]])
 targets.append((j,xy,set(b['stamp']),lead))
 r=results[j]=dict(xy=xy.tolist(),hard_lead_s=lead,far=[],near=[])
for t,g,o,same in streams(k):
 if t not in tr:continue
 pos,rot=tr[t]
 for j,xy,times,lead in targets:
  r=results[j];dist=np.max(abs((xy-pos[:2])@np.linalg.inv(rot[:2,:2].T)))
  if float(t) in times:
   p=o[obstacle(o)]
   inside=np.max(abs(p[:,:2]@rot[:2,:2].T+pos[:2]-xy),axis=1)<.5
   a=p[inside]@rot.T+pos
   r['far'].append([t,len(a),*np.median(a,axis=0).tolist(),float(np.ptp(a[:,2])),float(dist)])
  if dist<7.5 and t>min(times) and len(r['far'])>=3:
   center=np.median(np.array(r['far'])[:,2:5],axis=0)
   p=o[obstacle(o)]@rot.T+pos
   delta=np.linalg.norm(p-center,axis=1)
   u=g@rot.T+pos
   terrain=u[np.linalg.norm(u[:,:2]-center[:2],axis=1)<.5]
   r['near'].append([t,int(sum(delta<=.3)),int(sum(delta<=.5)),float(np.median(terrain[:,2])) if len(terrain) else None,float(dist)])
for j,r in results.items():
 a=np.array(r['far']);b=np.array(r.pop('near'),dtype=float)
 r['median_far_z']=round(float(np.median(a[:,4])),3)
 r['near_frames']=len(b)
 r['near_ground_z']=round(float(np.nanmedian(b[:,3])),3) if np.isfinite(b[:,3]).any() else None
 for col,rad in [(1,'30'),(2,'50')]:
  z=b[b[:,col]>=3,0]
  r['frames_'+rad]=len(z)
  r['repeated_'+rad]=bool(np.any(z[2:]-z[:-2]<=5e8))
 print(j,{n:v for n,v in r.items() if n!='far'},a[:,5].round(2))
Path('direct_check.json').write_text(json.dumps(results,indent=2))
