"""Recreate split indices only after checking pointwise agreement with recorded combined cloud."""
from pathlib import Path
import os,sys,subprocess,time,sqlite3,csv
import rclpy,numpy as np
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
H=Path(sys.argv[1])
folder=Path('bags/W2_navigation_20261214_141441')
W=Path.home()/'.cache/scout-continuous-w2/install'
def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def messages(topic,typ=PointCloud2):
 for f in sorted(folder.glob('*.db3')):
  db=sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True)
  for blob, in db.execute("select data from messages where topic_id=(select id from topics where name=?) order by timestamp",(topic,)):
   yield deserialize_message(blob,typ)
  db.close()
def streams():
 tf={ns(t):t for m in messages('/tf',TFMessage) for t in m.transforms if t.child_frame_id=='veh'}
 it=iter(messages('/rslidar_points_fairy'))
 raw=next(it)
 for m in messages('/all_lidars_preprocessed_ros'):
  st=ns(m)
  if st not in tf:continue
  while ns(raw)<st-2000:raw=next(it)
  assert abs(ns(raw)-st)<=2000
  yield st,tf[st],raw,m
if __name__=='__main__':
 assert os.getenv("ROS_LOCALHOST_ONLY")=="1" and os.getenv("ROS_DOMAIN_ID")=="191"
 rclpy.init()
 node=rclpy.create_node('classify_offline')
 base='/audit_'+str(os.getpid())
 raw='/rslidar_points_fairy'
 ng='/all_lidars_preprocessed_without_ground_ros';g='/all_lidars_preprocessed_ground_ros'
 pub=node.create_publisher(PointCloud2,base+raw,3)
 data={}
 for topic in [ng,g]:
  node.create_subscription(PointCloud2,base+topic,lambda m,k=topic:data.update({k:m}),5)
 cmd=[str(W/'lidar_preprocess/lib/lidar_preprocess/lidar_preprocess'),'--ros-args','--params-file',str(folder)+'_context/navigation_params.yaml','-p','isMultiLidar:=false','-p','parallel_filters:=true','-p','staticyaml_dir:='+str(W/'lidar_preprocess/share/lidar_preprocess/config/static_params.yaml')]
 for name in [raw,ng,g,'/all_lidars_preprocessed_ros','/all_lidars_preprocessed_ndt_ros']:cmd+=['-r',name+':='+base+name]
 proc=subprocess.Popen(cmd,stdout=(H/'preprocess.log').open('w'),stderr=subprocess.STDOUT)
 try:
  def wait(cond):
   end=time.monotonic()+6
   while not cond():
    assert time.monotonic()<end and proc.poll() is None,(list(data),proc.poll())
    rclpy.spin_once(node,timeout_sec=.01)
  wait(lambda:pub.get_subscription_count() and all(node.count_publishers(base+t) for t in [ng,g]))
  time.sleep(.2)
  with (H/'split.csv').open('w') as out:
   for i,(st,tr,r,m) in enumerate(streams()):
    data.clear();pub.publish(r);wait(lambda:len(data)==2)
    def xyzi(cloud):
     return np.frombuffer(cloud.data,'<f4').reshape(-1,cloud.point_step//4)[:,[0,1,2,4]]
    assert all(ns(x)==st for x in data.values())
    test=np.vstack([xyzi(data[ng]),xyzi(data[g])])
    assert np.array_equal(test,xyzi(m)),(i,st,test.shape,m.width)
    print(st,data[ng].width,data[g].width,sep=',',file=out,flush=True)
    if i%100==0:print(i,st,m.width,flush=True)
  assert i==635
 finally:
  proc.terminate();proc.wait(timeout=6);node.destroy_node();rclpy.shutdown()
