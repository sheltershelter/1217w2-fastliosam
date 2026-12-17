"""Reproject ground/non-ground to the world lattice used by obstacle_memory."""
from inspect_maps import *
from scipy.spatial.transform import Rotation
import json
counts={int(t):int(n) for t,n,g in csv.reader((H/'split.csv').open())}
trans={ns(t):t.transform for m in messages('/tf',TFMessage) for t in m.transforms if t.child_frame_id=='veh'}
rows=[];masks=[];keys=[(26,0),(26,1),(27,0),(27,1),(26,2),(27,2),(30,3)]
for m in messages('/all_lidars_preprocessed_ros'):
 t=ns(m)
 if t not in counts:continue
 assert ts[len(rows)]==t
 tr=trans[t];q=tr.rotation;z=tr.translation
 R=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
 row=dict(time=timekey(t),ns=t,tf_x=z.x,tf_y=z.y,yaw=np.arctan2(R[1,0],R[0,0]))
 pts=np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:,:3].astype(float)
 for label,p in [('ng',pts[:counts[t]]),('ground',pts[counts[t]:])]:
  p=p[(p[:,0]>=-3)&(p[:,0]<=8)&(abs(p[:,1])<=2.5)&(abs(p[:,2])<=3)]
  world=p[:,:2]@R[:2,:2].T+np.array([z.x,z.y])-.1225*R[:2,2]
  ij=np.floor(world/.30).astype(int)
  for x,y in keys:row[f'{label}_{x}_{y}']=np.sum((ij[:,0]==x)&(ij[:,1]==y))
  if label=='ng':
   i,j=np.floor((p[:,:2]+15)/.30).astype(int).T
   masks.append(np.bincount(100*j+i,minlength=10000).reshape(100,100))
   rear=p[(p[:,0]<-.6)&(p[:,0]>=-2.5)&(abs(p[:,1])<=1.5)]
   row.update(rear_points=len(rear),rear_x=np.median(rear[:,0]) if len(rear) else '',rear_y=np.median(rear[:,1]) if len(rear) else '')
 rows.append(row)
assert len(rows)==636
write('observations.csv',rows)
np.save(H/'hits.npy',np.stack(masks))
for k in rows[0]:
 if k.startswith(('ng_','ground_')):
  ids=[i for i,r in enumerate(rows) if r[k]]
  print(k,len(ids),sum(r[k] for r in rows),[(rows[group[0]]['time'],rows[group[-1]]['time']) for group in np.split(ids,np.flatnonzero(np.diff(ids)>1)+1) if len(group)][:8])
for i in range(5):print(list(rows[i].values())[:5])
for layer in [0,1]:
 a,b=maps[:,1,layer],maps[:,2,layer]
 assert np.array_equal(a>=99,b>=99)
 print(layer,Counter(zip(a[:3][a[:3]!=b[:3]],b[:3][a[:3]!=b[:3]])).most_common(3),np.sum((a[3:]==-1)&(b[3:]>=0)),np.sum((a[3:]>=0)&(b[3:]==-1)))
print(Counter((r['col'],r['row'],r['letter']) for r in read(v/'all323.csv')))
print(sum(int(r['path_count']) for r in read(v/'all323.csv') if r['letter']=='B'))
print(Counter(r['first_cells'] for r in read(v/'paths160.csv')))
