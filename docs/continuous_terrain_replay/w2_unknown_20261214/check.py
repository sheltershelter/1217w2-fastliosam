from pathlib import Path
import sqlite3,numpy as np
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TwistStamped
from rclpy.serialization import deserialize_message
y,x=np.mgrid[-49.5:50,-49.5:50]*.3
r=np.hypot(x,y)
edge=np.hypot(np.maximum(abs(x)-.15,0),np.maximum(abs(y)-.15,0))
masks=dict(all=r>=0,edge905=edge<=.905,near=r<=1.5,front=(x>0)&(x<3)&(abs(y)<.9),rear=(x<0)&(x>-1.5)&(abs(y)<.9),front5=(x>0)&(x<5)&(abs(y)<1.5))
print([(k,v.sum()) for k,v in masks.items()])
for p in [Path.home()/'bags_tmp/w2_align_20261211_1608',*[Path('bags/W2_navigation_20261214_'+i) for i in ['141201','141441']]]:
 a=[];w=[];print(p)
 for f in sorted(p.glob('*.db3')):
  db=sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True)
  for t,n,b in db.execute("select timestamp,name,data from messages join topics on topics.id=topic_id where name in ('/grid_cost_map/local_occupancy_grid_map','/grid_cost_map/global_occupancy_grid_map','/chassis/measured_twist') order by timestamp"):
   if n.startswith('/chassis'):
    m=deserialize_message(b,TwistStamped).twist;w.append((t/1e9,m.linear.x,m.angular.z));continue
   m=deserialize_message(b,OccupancyGrid);v=np.array(m.data)==-1
   if 'global' in n:print('global',v.sum(),v.size,v.mean());continue
   assert m.header.frame_id=='veh' and m.info.width==100 and abs(m.info.resolution-.3)<1e-6 and m.info.origin.position.x==m.info.origin.position.y==-15
   a.append([t/1e9]+[v.reshape(100,100)[z].sum() for z in masks.values()])
 a=np.array(a);w=np.array(w);t=a[:,0];i=np.searchsorted(w[:,0],t).clip(1,len(w))-1;move=(abs(w[i,1])>.05)&(abs(t-w[i,0])<.2)
 for label,sel in [('full',t>0),('after5',t-t[0]>=5),('moving',move),('after15',t-t[0]>=15),('slow15',(t-t[0]>=15)&(abs(w[i,1])<=.05)&(abs(t-w[i,0])<.2))]:
  b=a[sel,1:]
  if not len(b):continue
  print(label,len(b),'avg',b.mean(axis=0).round(2),'median',np.median(b,axis=0),'any%',((b>0).mean(axis=0)*100).round(1))
