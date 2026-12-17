from data import *
import rclpy,sys,time,subprocess
from sensor_msgs.msg import PointCloud2
cache=Path('/tmp/scout_p0_1215')
cache.mkdir(exist_ok=True)
prefix=Path.home()/'.cache/scout-continuous-w2/install/lidar_preprocess'
cfg=root/'bags/W2_navigation_20261214_141441_context/navigation_params.yaml'
proc=subprocess.Popen([str(prefix/'lib/lidar_preprocess/lidar_preprocess'),'--ros-args','-r','__node:=lidar_preprocess','--params-file',str(cfg),'-p','staticyaml_dir:='+str(prefix/'share/lidar_preprocess/config/static_params.yaml'),'-p','parallel_filters:=true','-p','isMultiLidar:=false'],stdout=open(cache/'node.log','w'),stderr=subprocess.STDOUT)
try:
 rclpy.init()
 node=rclpy.create_node('offline_p0')
 pub=node.create_publisher(PointCloud2,raw,4)
 out={}
 subs=[node.create_subscription(PointCloud2,n,lambda m,n=n:out.update({n:m}),4) for n in (obs,ground)]
 time.sleep(1.5)
 for k in sys.argv[1:]:
  target=cache/k;target.mkdir(exist_ok=True)
  for i,(_,_,m) in enumerate(read(k,raw)):
   t=stamp(m)//1000*1000
   for retry in range(4):
    out.clear();pub.publish(m);end=time.monotonic()+1.0
    while len(out)<2 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    if len(out)==2 and all(abs(stamp(o)-t)<=2000 for o in out.values()):break
   else:raise RuntimeError((proc.poll(),out.keys(),t))
   np.savez(target/f'{t}.npz',g=points(out[ground]),o=points(out[obs]))
   if i%300==0:print(k,i,flush=True)
  print(k,'done',i+1,flush=True)
finally:
 proc.terminate();proc.wait(timeout=5)
