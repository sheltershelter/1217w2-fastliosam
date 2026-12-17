from analyze import *
import numpy as np
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid
import struct
from scipy.spatial.transform import Rotation
out=Path(__file__).parent
dbs=sorted(Path('bags/W2_navigation_20261216_155624').glob('*.db3'),key=lambda t:int(t.stem.split('_')[-1]))
def msg(topic,typ,a=0,b=2000000000):
 for p in dbs:
  with sqlite3.connect(p.resolve().as_uri()+'?mode=ro',uri=True) as db:
   for r,data in db.execute("select timestamp,"+('data' if typ else 'substr(data,1,12)')+" from messages where timestamp between ? and ? and topic_id=(select id from topics where name=?) order by timestamp",(int(a*1e9),int(b*1e9),topic)):
    if typ:yield r/1e9,deserialize_message(data,typ)
    else:
     sec,ns=struct.unpack('<II',data[4:12]);yield r/1e9,sec+ns/1e9
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2
T=1797408059
raw='/rslidar_points_fairy';pre='/all_lidars_preprocessed_ros';grid='/grid_cost_map/local_grid_map'
def frames(name,typ,a=-5,b=7):return msg(name,typ,T+a,T+b)
Path("/tmp/rider1616").mkdir(exist_ok=True)
if len(sys.argv)>1:
 for name,typ in [(raw,PointCloud2),(pre,PointCloud2),(grid,GridMap),('/tf',TFMessage)]:
  r,m=next(frames(name,typ,0,1))
  if name=='/tf':print(m.transforms[0]);continue
  print(name,m.header,m.layers if name==grid else (m.width,m.point_step,[(f.name,f.offset)for f in m.fields]))
 for _,m in msg('/tf_static',TFMessage):
  for v in m.transforms: print(v.header.frame_id,v.child_frame_id,v.transform)
 exit()
tf={ts(v.header.stamp):v.transform for _,m in frames('/tf',TFMessage,-7,17) for v in m.transforms if v.child_frame_id=='veh'}
q=np.array([10.392,-1.688])
def mat(t):
 v=tf[min(tf,key=lambda z:abs(z-t))];a=v.rotation;b=v.translation
 return Rotation.from_quat([a.x,a.y,a.z,a.w]).as_matrix(),np.array([b.x,b.y,b.z])
def arr(m,n):return np.array(m.data[m.layers.index(n)].data).reshape(100,100)[::-1,::-1]
for r,m in frames(grid,GridMap,-.4,1):
 t=ts(m.header.stamp);n,l,h,c=[arr(m,k) for k in ('terrain_observation_count','elevation_low','elevation_high','traversability')]
 print('grid',fmt(t),n[46,64],l[46,64],h[46,64],c[46,64],[(i-64,j-46,int(n[j,i]),round(float(l[j,i]),2),round(float(h[j,i]),2)) for j,i in zip(*np.where(c>=.99)) if abs(i-64)+abs(j-46)<=2])
for topic in (raw,pre):
 pts=[]
 for r,m in frames(topic,PointCloud2,-5,15):
  t=ts(m.header.stamp);R,b=mat(t)
  a=np.ndarray((m.width*m.height,3),dtype='<f4',buffer=m.data,strides=(m.point_step,4)).astype(float)
  if topic==raw:a+=[-.003,0,.5525]
  a=a[np.isfinite(a).all(1)]
  x=a@R.T+b; x=x[np.linalg.norm(x[:,:2]-q,axis=1)<7]
  pts.append(np.c_[np.full(len(x),t-T),x])
  z=x[np.linalg.norm(x[:,:2]-q,axis=1)<.7,2]
  if len(z):print(topic,fmt(t),len(z),np.percentile(z,[0,50,95,100]).round(2))
 np.save(Path("/tmp/rider1616")/(topic[1:]+'.tmp.npy'),np.vstack(pts))
_,g=next(msg('/grid_cost_map/global_occupancy_grid_map',OccupancyGrid))
p=g.info.origin.position
prev=set()
for r,m in frames('/processed_map',OccupancyGrid,-1,13):
 ids=set(np.flatnonzero((np.array(m.data)>=99)&(np.array(g.data)<99)))
 i=np.array(sorted(ids-prev),int);prev=ids
 if r<T+9:continue
 pts=np.c_[i%g.info.width,i//g.info.width]*g.info.resolution+[p.x+.1,p.y+.1]
 print('added',fmt(r),len(i),pts.round(2).tolist()[:6])
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
fig,axes=plt.subplots(1,2,figsize=(10,4))
for topic in (raw,pre):
 a=np.load('/tmp/rider1616/'+topic[1:]+'.tmp.npy')
 b=a[(a[:,3]>1.25)&(a[:,1]>12)&(a[:,0]>9.9)&(a[:,0]<13)]
 times=np.unique(b[:,0]);centers=np.array([np.median(b[b[:,0]==t,1:3],axis=0) for t in times])
 print(topic,'velocity',np.polyfit(times,centers,1)[0])
 if topic!=raw:continue
 for t in times:print('track',fmt(T+t),np.median(b[b[:,0]==t,1:3],axis=0).round(2))
 for t in [-4,-2,0,2,4]:
  c=a[(a[:,0]>=t)&(a[:,0]<t+.5)&(a[:,3]>.6)&(np.linalg.norm(a[:,1:3]-q,axis=1)<1)]
  print('low',fmt(T+t),np.median(c[:,1:],axis=0).round(2))
 for ax,t in zip(axes,[.078,10.9]):
  u=min(np.unique(a[:,0]),key=lambda x:abs(x-t))
  x=a[a[:,0]==u]
  if t<1:
   x=x[abs(x[:,1]-9.66)<.36];x=x[abs(x[:,2]+2.1)<.8]
  else:x=x[abs(x[:,1]-14.0)<.55];x=x[abs(x[:,2]+.2)<1.45]
  ax.scatter(-x[:,2]+(-2.1 if t<1 else -.2),x[:,3]-.41,s=1,c='#116387')
  ax.set(xlim=(-1.5,1.5),ylim=(-.1,2),xlabel='水平距离（米）',title=fmt(T+u)+('  低矮固定物' if t<1 else '  快速横穿目标'))
  ax.set_aspect('equal');ax.grid(alpha=.2)
axes[0].set_ylabel('相对附近地面高度（米，约）')
fig.tight_layout();fig.savefig(out/'rider.png',dpi=135)
