from base import *
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid
import struct
from scipy.spatial.transform import Rotation
out=Path(__file__).parent
dbs=sorted(Path('bags/W2_navigation_20261215_152453').glob('*.db3'),key=lambda t:int(t.stem.split('_')[-1]))
def msg(topic,typ,a=0,b=2000000000):
 for p in dbs:
  with sqlite3.connect(p.resolve().as_uri()+'?mode=ro',uri=True) as db:
   for r,data in db.execute("select timestamp,"+('data' if typ else 'substr(data,1,12)')+" from messages where timestamp between ? and ? and topic_id=(select id from topics where name=?) order by timestamp",(int(a*1e9),int(b*1e9),topic)):
    if typ:yield r/1e9,deserialize_message(data,typ)
    else:
     sec,ns=struct.unpack('<II',data[4:12]);yield r/1e9,sec+ns/1e9
for topic in ['/rslidar_points_fairy','/all_lidars_preprocessed_ros','/ndt_out/ndt_pose','/grid_cost_map/local_occupancy_grid_map']:
 rows=list(msg(topic,None))
 gaps=np.diff([s for r,s in rows]);print(topic,len(rows),np.round(np.percentile([(r-s)*1000 for r,s in rows],[50,95,99,100]),1))
 print([(fmt(rows[j][1]),fmt(rows[j+1][1]),round(gaps[j],4)) for j in np.where(gaps>.16)[0]][:10])
 for t in [1797319944.676774,1797319983.676468]:
  print(fmt(t),[(fmt(s),round((r-t)*1e3,2),round((r-s)*1e3,2))for r,s in rows if t-.4<s<t-.1])
def arr(m,n):
 return np.array(m.data[m.layers.index(n)].data).reshape(round(m.info.length_y/m.info.resolution),-1)[::-1,::-1]
_,g=next(msg('/grid_cost_map/global_grid_map',GridMap))
_,base=next(msg('/grid_cost_map/global_occupancy_grid_map',OccupancyGrid))
b=np.array(base.data); p=base.info.origin.position
for t,m in msg('/processed_map',OccupancyGrid,1797319557,1797319602):
 ids=np.where((np.array(m.data)>=99)&(b<99))[0]
 pts=np.c_[ids%base.info.width,ids//base.info.width]*base.info.resolution+np.array([p.x,p.y])+.5*base.info.resolution
 dist=np.linalg.norm(pts-xy(pos(t)),axis=1)
 print('overlay',fmt(t),len(ids),sum(dist<4),round(min(dist,default=999),2))
origin=np.array([g.info.pose.position.x-g.info.length_x*.5,g.info.pose.position.y-g.info.length_y*.5])
cost=arr(g,'traversability');count=arr(g,'terrain_observation_count')
tf={ts(v.header.stamp):v.transform for r,m in load('tf') for v in m.transforms if v.child_frame_id=='veh'}
def project(t,v):
 q=tf[t].rotation; tr=tf[t].translation
 R=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
 return v@R[:2,:2].T+np.array([tr.x,tr.y])-.1225*R[:2,2]
# Positive-area intersection at the recorded resolution for a centered disk.
res=gr[0][1].info.resolution
cells=np.array([[i,j]for i in range(48,52)for j in range(48,52) if sum(max(0,-15+k*res,15-(k+1)*res)**2 for k in [i,j])<.30**2])
pts=(cells-49.5)*.30
prior=[];hard=[]
for rx,m in msg('/grid_cost_map/local_grid_map',GridMap,1797319540,1797319602):
 t=ts(m.header.stamp)
 if t not in tf:continue
 n,e,h,c=[arr(m,k) for k in ['terrain_observation_count','elevation_low','elevation_high','traversability']]
 if rx>goals[1][0] and rx<goals[2][0]:
  for (i,j),v in zip(cells,pts):
   query=project(t,v+np.array([[0,0],[1,1],[-1,1],[1,-1],[-1,-1]])*.1497)
   x,y=np.floor((query-origin)/g.info.resolution).astype(int).T
   a=cost[y,x];valid=np.isfinite(a)&((count[y,x]>=1)|(a<1.))
   prior.append([fmt(t),i,j,round(v[0],2),round(v[1],2),*query[0],sum(valid),round(max(a[valid]),4)if valid[0]and sum(valid)>=3 else None,n[j,i],c[j,i]])
 j,i=np.where((n>0)&(c>=.99))
 ij=np.c_[i,j];loc=(ij-49.5)*.30
 if len(ij)==0:continue
 wp=project(t,loc)
 for k in np.where(np.linalg.norm(wp-[13.22,-4.78],axis=1)<3.5)[0]:
  x,y=ij[k];hard.append([fmt(t),*loc[k].round(2),*wp[k].round(3),round(np.linalg.norm(wp[k]-[13.22,-4.78]),3),int(n[y,x]),round(e[y,x],3),round(h[y,x],3)])
for file,title,rows in [('prior','at i j x y wx wy support prior count local',prior),('measured','at x y wx wy dist_to_stop points low high',hard)]:
 with (out/(file+'.csv')).open('w') as f:
  w=csv.writer(f,lineterminator='\n');w.writerow(title.split());w.writerows(rows)
print('prior',Counter((r[3],r[4],r[7],r[8],r[9])for r in prior).most_common(16))
print('near stop',len(hard),sorted(hard,key=lambda r:r[5])[:5])
