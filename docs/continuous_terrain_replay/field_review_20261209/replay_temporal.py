import argparse,json,signal,subprocess,threading,time,sqlite3
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile,DurabilityPolicy
from rcl_interfaces.msg import Log
ROOT=Path('/home/shelter/ros2_ws')
W2=Path('/home/shelter/.cache/scout-continuous-w2/install')
START=1796783440974028989
parser=argparse.ArgumentParser()
parser.add_argument('--window',type=float,required=True)
parser.add_argument('--out',required=True)
args=parser.parse_args()
if args.window > 8:
 Path(args.out).write_text(json.dumps(dict(window=args.window,status="unsupported_by_current_code",reason="temporal_ground_window_sec is validated as <=8.0 in build_cost_map_core.cpp"),indent=2))
 print("12 second window unsupported by current code",flush=True)
 raise SystemExit(0)
rclpy.init()
node=Node('temporal_review')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
rows=[]; logs=[]
ready=threading.Event()
latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid,'/grid_cost_map/global_occupancy_grid_map',lambda m:ready.set() if m.data else None,latch)
global_pub=node.create_publisher(PointCloud2,'/global_laser_cloud_map',latch)
db=sqlite3.connect('file:/home/shelter/data/bags/stage4_w2_flat_20261209_1030/stage4_w2_flat_20261209_1030_0.db3?mode=ro',uri=True)
blob=db.execute("SELECT data FROM messages JOIN topics ON topics.id=topic_id WHERE name='/global_laser_cloud_map' LIMIT 1").fetchone()[0]
global_cloud=deserialize_message(blob,PointCloud2)
db.close()
def receive(m):
 if not m.data:return
 a=np.array(m.data).reshape(m.info.height,m.info.width)
 x=m.info.origin.position.x+(np.arange(m.info.width)+.5)*m.info.resolution
 y=m.info.origin.position.y+(np.arange(m.info.height)+.5)*m.info.resolution
 s=m.header.stamp.sec*10**9+m.header.stamp.nanosec
 row=dict(stamp_ns=s,t=(s-START)/1e9,age_s=(node.get_clock().now().nanoseconds-s)/1e9)
 for label,xlo,xhi,yhi in [('front',0,8,1),('near',0,2.4,1),('footprint',-.45,.65,.30)]:
  v=a[np.ix_(abs(y)<=yhi,(x>=xlo)&(x<=xhi))]
  row[label]=dict(unknown=int((v<0).sum()),hard=int((v>=99).sum()),soft=int(((v>0)&(v<99)).sum()),total=v.size)
 rows.append(row)
node.create_subscription(OccupancyGrid,'/grid_cost_map/local_occupancy_grid_map',receive,100)
node.create_subscription(Log,'/rosout',lambda m:logs.append(m.msg) if 'Terrain prior TF:' in m.msg else None,100)
stop=threading.Event()
def spin():
 while not stop.is_set():rclpy.spin_once(node,timeout_sec=.05)
thread=threading.Thread(target=spin);thread.start()
cmd=[str(W2/'grid_cost_map/lib/grid_cost_map/build_cost_map'),'--ros-args','--params-file',str(W2/'grid_cost_map/share/grid_cost_map/config/legacy_terrain_filters.yaml'),'--params-file',str(ROOT/'src/common/config/scout_mini_continuous_trial.yaml'),'-p','use_sim_time:=true','-p',f'enable_temporal_ground_prior:={str(args.window>0).lower()}','-p',f'temporal_ground_window_sec:={max(8.,args.window)}']
out=Path(args.out)
with out.with_suffix('.log').open('w') as log:
 proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
 try:
  deadline=time.monotonic()+10
  while global_pub.get_subscription_count()==0 and time.monotonic()<deadline:
   time.sleep(.1)
  global_pub.publish(global_cloud)
  assert ready.wait(70), 'global map initialization failed'
  time.sleep(.3)
  bag=subprocess.run(['ros2','bag','play','/home/shelter/data/bags/stage4_w2_flat_20261209_1030','--clock','100','--topics','/rslidar_points_fairy','/all_lidars_preprocessed_ros','/all_lidars_preprocessed_ground_ros','/all_lidars_preprocessed_without_ground_ros','/tf','/tf_static'],stdout=subprocess.DEVNULL,stderr=log,timeout=110)
  early=proc.poll() is not None
 finally:
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=5)
   except subprocess.TimeoutExpired:proc.kill();proc.wait()
  stop.set();thread.join();node.destroy_node();rclpy.shutdown()
out.write_text(json.dumps(dict(window=args.window,bag_returncode=bag.returncode,early_exit=early,map_returncode=proc.returncode,rows=rows,tf_logs=logs),indent=2))
assert not early and bag.returncode==0 and rows
print(args.window,len(rows),flush=True)
