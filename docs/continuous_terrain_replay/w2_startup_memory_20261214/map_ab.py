"""Three-node replay, no driver, planner or controller. Only local isolated topics."""
from split import *
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile,DurabilityPolicy
from copy import copy
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='191'
fault='--empty-ground' in sys.argv
rclpy.init()
node=rclpy.create_node('offline_startup')
prefix='/startup_'+str(os.getpid())
def pub(typ,name,latched=False):
 return node.create_publisher(typ,prefix+name,QoSProfile(depth=2,durability=DurabilityPolicy.TRANSIENT_LOCAL) if latched else 8)
g='/all_lidars_preprocessed_ground_ros';ng='/all_lidars_preprocessed_without_ground_ros';c='/all_lidars_preprocessed_ros';raw='/rslidar_points_fairy'
topics=[g,ng,c,raw]
gp,npub,cp,rp=[pub(PointCloud2,t) for t in topics]
tp=pub(TFMessage,'/tf');ts=pub(TFMessage,'/tf_static',True)
mp=pub(PointCloud2,'/global_laser_cloud_map',True);clk=pub(Clock,'/clock')
variants=['installed','source','gated']
cfg=(Path(str(folder)+'_context')/'navigation_params.yaml').read_text()
procs=[];ready={};res={};layers={}
def wait(cond,sec=8):
 end=time.monotonic()+sec
 while not cond():
  if time.monotonic()>end or any(p.poll()!=None for p in procs):raise RuntimeError((len(ready),list(res),list(layers)))
  rclpy.spin_once(node,timeout_sec=.01)
def subset(m,start,end):
 a=copy(m);a.width=end-start;a.row_step=a.width*m.point_step;a.data=m.data[start*m.point_step:end*m.point_step]
 return a
def terrain(m):
 assert m.inner_start_index==m.outer_start_index==0
 a=np.array(m.data[m.layers.index('traversability')].data).reshape(100,100)[::-1,::-1]
 return np.where(np.isfinite(a),np.floor(a*100+.5),-1).astype(np.int8)
try:
 for k in variants:
  name='startup_'+k
  p=H/(k+'.yaml');p.write_text(cfg.replace('/grid_cost_map:', '/'+name+':',1))
  cmd=[str(W/'grid_cost_map/lib/grid_cost_map/build_cost_map' if k=='installed' else H/'build/build_cost_map'),'--ros-args','--params-file',str(p),'-r','__node:='+name,'-p','use_sim_time:=true','--log-level',name+':=debug']
  cmd+=['-p','enable_global_obstacle_replan:=true']
  if k=='gated':cmd+=['-p','gate_startup_history:=true']
  for src in topics+['/tf','/tf_static','/global_laser_cloud_map','/clock']:cmd+=['-r',src+':='+prefix+src]
  for topic in ['global_grid_map','global_occupancy_grid_map','local_grid_map','local_occupancy_grid_map','global_terrain_cost']:
   dest=prefix+'/'+k+'/'+topic
   cmd+=['-r','/grid_cost_map/'+topic+':='+dest]
   if topic=='global_occupancy_grid_map':node.create_subscription(OccupancyGrid,dest,lambda m,j=k:ready.update({j:m}),3)
   if topic=='local_occupancy_grid_map':node.create_subscription(OccupancyGrid,dest,lambda m,j=k:res.update({j:m}),3)
   if topic=='local_grid_map':node.create_subscription(GridMap,dest,lambda m,j=k:layers.update({j:m}),3)
  procs.append(subprocess.Popen(cmd,stdout=(H/(('fault_' if fault else '')+k+'.log')).open('w'),stderr=subprocess.STDOUT))
 wait(lambda:all(x.get_subscription_count()>=len(variants) for x in [gp,npub,cp,rp,mp,tp,clk,ts]),15)
 glob=next(messages('/global_laser_cloud_map'))
 clk.publish(Clock(clock=glob.header.stamp))
 ts.publish(TFMessage(transforms=[t for msg in messages('/tf_static',TFMessage) for t in msg.transforms]))
 mp.publish(glob)
 wait(lambda:len(ready)==len(variants),20)
 orig=next(messages('/grid_cost_map/global_occupancy_grid_map',OccupancyGrid))
 print("global differences",[(k,np.count_nonzero(np.asarray(v.data)!=np.asarray(orig.data))) for k,v in ready.items()],flush=True)
 assert all(v.data==orig.data for v in ready.values())
 split={int(t):(int(n),int(a)) for t,n,a in csv.reader((H/'split.csv').open())}
 arr=[];stamps=[]
 for i,(st,tr,r,m) in enumerate(streams()):
  n,a=split[st];assert n+a==m.width
  res.clear();layers.clear()
  clk.publish(Clock(clock=m.header.stamp))
  tp.publish(TFMessage(transforms=[tr]))
  gp.publish(subset(m,n,n if fault and i==2 else n+a));npub.publish(subset(m,0,n))
  rp.publish(r)
  time.sleep(.014)
  cp.publish(m)
  wait(lambda:len(res)==len(layers)==len(variants))
  assert all(ns(x)==st for x in [*res.values(),*layers.values()])
  if i < (5 if fault else 3):
   layer=layers['gated']
   values=np.asarray(layer.data[layer.layers.index('traversability')].data)
   assert not ((values>=0)&(values<=.50)).any()
  arr.append(np.stack([[np.array(res[k].data).reshape(100,100),terrain(layers[k])] for k in variants]))
  stamps.append(st)
  if i%100==0:print(i,flush=True)
  if fault and i==27:break
 assert len(stamps)==(28 if fault else 636)
 arr=np.stack(arr)
 assert np.array_equal(arr[:,1]>=99,arr[:,2]>=99)
 np.savez(H/('fault.npz' if fault else 'map_ab.npz'),t=stamps,maps=arr)
finally:
 for p in procs:p.terminate()
 for p in procs:p.wait(timeout=10)
 node.destroy_node();rclpy.shutdown()
