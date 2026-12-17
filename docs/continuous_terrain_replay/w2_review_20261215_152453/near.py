from base import *
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
out=Path(__file__).parent
tf={ts(v.header.stamp):v.transform for r,m in load('tf') for v in m.transforms if v.child_frame_id=='veh'}
dbs=sorted(Path('bags/W2_navigation_20261215_152453').glob('*.db3'),key=lambda t:int(t.stem.split('_')[-1]))
rows=[]
for p in dbs[:4]:
 with sqlite3.connect(p.resolve().as_uri()+'?mode=ro',uri=True) as db:
  for blob, in db.execute("select data from messages where topic_id=(select id from topics where name='/all_lidars_preprocessed_ros') and timestamp<1797319601500000000 order by timestamp"):
   m=deserialize_message(blob,PointCloud2);t=ts(m.header.stamp)
   if t not in tf:continue
   tr=tf[t];q=tr.rotation;R=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
   s=tr.translation
   if math.hypot(s.x-13.22,s.y+4.78)>10:continue
   pp=np.frombuffer(m.data,'<f4').reshape(-1,m.point_step//4)[:,:3]
   a=pp[(pp[:,0]>=-3)&(pp[:,0]<=8)&(abs(pp[:,1])<=2.5)&(abs(pp[:,2])<=3)]
   w=a[:,:2]@R[:2,:2].T+np.array([s.x,s.y])-.1225*R[:2,2]
   d=np.linalg.norm(w-[13.22,-4.78],axis=1)
   for k in [0.6,1.0]:
    sel=d<k
    if not sel.any():continue
    b=a[sel];u=w[sel];high=b[:,2]>-.05
    rows.append([fmt(t),k,len(b),sum(high),*b.min(0).round(3),*b.max(0).round(3),*u.mean(0).round(3)])
with (out/'near.csv').open('w')as f:
 z=csv.writer(f,lineterminator='\n');z.writerow('stamp radius total above_neg005 minx miny minz maxx maxy maxz wx wy'.split());z.writerows(rows)
for k in [0.6,1.]:
 r=[a for a in rows if a[1]==k];h=[a for a in r if a[3]]
 print(k,len(r),len(h),r[0],r[-1],h[:2],h[-3:])
