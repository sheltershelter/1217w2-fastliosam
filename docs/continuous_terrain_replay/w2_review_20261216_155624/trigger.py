from base import *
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
from scipy.ndimage import distance_transform_edt
_,g=next(msg('/grid_cost_map/global_occupancy_grid_map',OccupancyGrid))
t,old=next((r,m) for r,m in paths if len(m.poses)==86)
end,new=next((r,m) for r,m in paths if len(m.poses)==43)
def dev(route,pts):
 points=np.array([xy(s.pose) for s in route.poses]);u=points[:-1];v=np.diff(points,axis=0)
 delta=pts[:,None,:]-u[None,:,:]
 frac=np.clip((delta*v).sum(2)/np.maximum((v*v).sum(1),1e-10),0,1)
 return np.linalg.norm(delta-frac[:,:,None]*v,axis=2).min(1)
p=xy(g.info.origin);res=g.info.resolution
lastids=set()
for r,m in msg('/processed_map',OccupancyGrid,end-12,end+1):
 ids=set(np.where((np.array(m.data)>=99)&(np.array(g.data)<99))[0])
 added=np.array(sorted(ids-lastids),dtype=int);lastids=ids
 if r<end-4:continue
 pts=np.c_[added%g.info.width,added//g.info.width]*res+p+res/2
 q=xy(pos(r));phi=yaw(pos(r).orientation);R=np.array([[math.cos(phi),-math.sin(phi)],[math.sin(phi),math.cos(phi)]])
 print(fmt(r),len(ids),len(added),q.round(2),np.degrees(phi).round(2))
 for idx,a,b,c,d in zip(added,pts,(pts-q)@R,dev(old,pts),dev(new,pts)):
  if c<1.1:print(idx,a.round(2),b.round(2),round(c,3),round(d,3),g.data[idx])
tf={ts(v.header.stamp):v.transform for r,m in load('tf') for v in m.transforms if v.child_frame_id=='veh'}
for r,m in subset(gr,end-1.25,end+.05):
 tr=tf[ts(m.header.stamp)];phi=yaw(tr.rotation);R=np.array([[math.cos(phi),-math.sin(phi)],[math.sin(phi),math.cos(phi)]])
 ids=np.flatnonzero(np.array(m.data)>=99);z=m.info.resolution
 loc=xy(m.info.origin)+(np.c_[ids%m.info.width,ids//m.info.width]+.5)*z
 loc=loc[(loc[:,0]>=.35-z/2)&(loc[:,0]<=4.5+z/2)&(abs(loc[:,1])<=1.2+z/2)]
 cells=((loc@R.T+np.array([tr.translation.x,tr.translation.y])-p)/res).astype(int)
 delta=abs(cells-[125738%g.info.width,125738//g.info.width]).sum(axis=1)
 print(fmt(r),fmt(ts(m.header.stamp)),[(a.round(2).tolist(),b)for a,b in zip(loc,delta)if b<=1])
