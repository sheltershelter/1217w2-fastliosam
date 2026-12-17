from common.msg import GlobalTerrainCost
import os,subprocess as sp,signal,rclpy,time,numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
rclpy.init()
n=rclpy.create_node('offline_cost_capture')
got=set()
def cb(m,k):
 if k in got:return
 if isinstance(m,GlobalTerrainCost):
  np.save("clearance_costs.npy",np.array(m.clearance_costs));m=m.baseline
 i=m.info;p=i.origin.position
 a=np.array(m.data).reshape(i.height,i.width)
 np.savez_compressed(k+'.npz',grid=a,xy=[p.x,p.y],res=i.resolution,frame=m.header.frame_id)
 print(k,m.header.frame_id,a.shape,p,i.resolution,np.unique(a),flush=True);got.add(k)
topics=['/processed_map','/grid_cost_map/global_terrain_cost','/grid_cost_map/global_occupancy_grid_map']
for t in topics:n.create_subscription(GlobalTerrainCost if "terrain" in t else OccupancyGrid,t,lambda m,k=t.split('/')[-1]:cb(m,k),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
ps=[]
try:
 args=['params_file:='+os.environ['W2_PARAMS'],'global_clearance_auto:=true','global_obstacle_replan:=true']
 for pkg,file,extra in [('global_planning','global_planning',args),('grid_cost_map','start',args),('ndt_localizer','map_loader',['map_file:='+os.path.abspath('../../../height_abcd/B/global.pcd')])]:
  ps.append(sp.Popen(['ros2','launch',pkg,file+'.launch.py']+extra,start_new_session=True,stdout=open(pkg+'.log','w'),stderr=sp.STDOUT))
 end=time.time()+240
 while time.time()<end and len(got)<3:rclpy.spin_once(n,timeout_sec=.2)
finally:
 for p in ps:
  if p.poll() is None:p.send_signal(signal.SIGINT)
 for p in ps:p.wait(timeout=10)
 n.destroy_node();rclpy.shutdown()
