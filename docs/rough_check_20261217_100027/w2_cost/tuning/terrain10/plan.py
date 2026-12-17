from common.msg import GlobalTerrainCost
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
import subprocess,signal,time,os,array,rclpy,numpy as np
rclpy.init();n=rclpy.create_node('offline_parameter_check')
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub=n.create_publisher(GlobalTerrainCost,'/grid_cost_map/global_terrain_cost',q)
res=[]
n.create_subscription(OccupancyGrid,'/processed_map',lambda m:res.append(m),q)
d=np.load('terrain10/'+os.environ['CASE']+'.npz');g=d['grid']
t=GlobalTerrainCost();m=t.baseline;m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
m.info.height,m.info.width=g.shape;m.info.resolution=float(d['res']);m.info.origin.position.x,m.info.origin.position.y=map(float,d['xy']);m.info.origin.orientation.w=1.
m.data=array.array('b',g.tobytes());t.clearance_costs=array.array('b',np.full(g.shape,-1,'i1').tobytes())
p=subprocess.Popen(['ros2','launch','global_planning','global_planning.launch.py','params_file:='+os.environ['W2_PARAMS'],'global_clearance_auto:=true','global_obstacle_replan:=true'],start_new_session=True)
try:
 end=time.time()+25
 while not pub.get_subscription_count() and time.time()<end:rclpy.spin_once(n,timeout_sec=.1)
 pub.publish(t)
 while not res and time.time()<end:rclpy.spin_once(n,timeout_sec=.1)
 assert res
 a=np.array(res[-1].data).reshape(g.shape)
 print('changed:',(a!=g).sum());assert np.array_equal(g,a)
 np.savez_compressed('terrain10/'+os.environ['CASE']+'_verified.npz',grid=a,xy=d['xy'],res=d['res'],frame=res[-1].header.frame_id)
 from geometry_msgs.msg import PoseStamped,TransformStamped
 from nav_msgs.msg import Path
 from tf2_ros import TransformBroadcaster
 from data import xy,x,y,r
 from scipy.spatial import cKDTree
 import math
 ty,tx=np.where(np.load('terrain10/'+os.environ['CASE']+'.npz')['hard'])
 tree=cKDTree(np.c_[x+(tx+.5)*r,y+(ty+.5)*r])
 tf=TransformBroadcaster(n);go=n.create_publisher(PoseStamped,'/move_base_simple/goal',1)
 paths=[]
 n.create_subscription(Path,'/global_planning/path',lambda msg:paths.append(msg),q)
 def spin(dt):
  until=time.monotonic()+dt
  while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.01)
 def pose(u):
  i=int(50*u);dx,dy=xy[i+5,:2]-xy[i-5 if i>=5 else 0,:2]
  yaw=math.atan2(dy,dx);m=PoseStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
  m.pose.position.x,m.pose.position.y=map(float,xy[i,:2]);m.pose.orientation.z=math.sin(yaw/2);m.pose.orientation.w=math.cos(yaw/2)
  return m
 spin(.4)
 for st,en in [(0,45),(45,100),(100,145),(145,195),(195,228),(228,233),(233,242),(242,255),(255,279),(5,45),(5,100)]:
  for _ in range(4):
   a0=pose(st);t=TransformStamped();t.header=a0.header;t.child_frame_id='veh';t.transform.translation.x=a0.pose.position.x;t.transform.translation.y=a0.pose.position.y;t.transform.rotation=a0.pose.orientation;tf.sendTransform(t);spin(.035)
  paths.clear();goal=pose(en);go.publish(goal)
  deadline=time.monotonic()+2.
  while time.monotonic()<deadline:
   spin(.04)
   valid=[v for v in paths if v.poses and v.header.stamp==goal.header.stamp]
   if valid:break
  if not valid: print('ROUTE',st,en,'FAIL',flush=True);continue
  pts=np.array([[v.pose.position.x,v.pose.position.y] for v in valid[-1].poses])
  assert np.max(np.linalg.norm(pts[[0,-1]]-xy[[st*50,en*50],:2],axis=1))<.002
  ds=np.linalg.norm(np.diff(pts,axis=0),axis=1);s=np.r_[0,ds.cumsum()]
  pxy=np.stack([np.interp(np.r_[np.arange(0,s[-1],.02),s[-1]],s,b) for b in pts.T],1)
  dist=tree.query(pxy)[0].min()
  xx,yy=np.floor((pxy-[x,y])/r).astype(int).T
  print('ROUTE',st,en,'OK',round(s[-1],2),round(ds.max(),3),round(dist,3),sum((g[yy,xx]>=99)|(g[yy,xx]<0)),flush=True)
  np.save('terrain10/'+os.environ['CASE']+f'_{st}_{en}.npy',pts)
finally:
 p.send_signal(signal.SIGINT);p.wait(timeout=15);n.destroy_node();rclpy.shutdown()
