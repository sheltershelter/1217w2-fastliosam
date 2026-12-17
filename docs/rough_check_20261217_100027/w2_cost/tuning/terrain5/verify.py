from common.msg import GlobalTerrainCost
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
import subprocess,signal,time,os,array,rclpy,numpy as np
rclpy.init();n=rclpy.create_node('offline_parameter_check')
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub=n.create_publisher(GlobalTerrainCost,'/grid_cost_map/global_terrain_cost',q)
res=[]
n.create_subscription(OccupancyGrid,'/processed_map',lambda m:res.append(m),q)
d=np.load('terrain5/'+os.environ['CASE']+'.npz');g=d['grid']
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
 np.savez_compressed('terrain5/'+os.environ['CASE']+'_verified.npz',grid=a,xy=d['xy'],res=d['res'],frame=res[-1].header.frame_id)
finally:
 p.send_signal(signal.SIGINT);p.wait(timeout=15);n.destroy_node();rclpy.shutdown()
