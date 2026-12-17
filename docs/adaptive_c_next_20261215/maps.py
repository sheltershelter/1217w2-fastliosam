from split import *
from data import read,path,ground,obs,allp,raw
import json,math,importlib.util
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile,DurabilityPolicy
from copy import copy
from scipy.spatial.transform import Rotation
from collections import Counter
k=sys.argv[2]; stress='--stress' in sys.argv
repeat='--repeat' in sys.argv;guard=True;dest=H/('forced' if '--forced' in sys.argv else k);dest.mkdir(exist_ok=True)
O=Path(__file__).parent
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID'] in ['181','182']
tf={ns(t):t for _,_,m in read(k,'/tf') for t in m.transforms if t.child_frame_id=='veh'}
tw=[(rx,m.twist.linear.x,m.twist.angular.z) for rx,_,m in read(k,'/chassis/measured_twist')]
paths=[(rx,[[v.pose.position.x,v.pose.position.y] for v in m.poses]) for rx,_,m in read(k,path)]
ts=[ns(m) for _,_,m in read(k,'/grid_cost_map/local_occupancy_grid_map') if ns(m) in tf]
if k=='141441':ts=sorted(int(a[0]) for a in csv.reader(open(H/'split.csv')))
assert len(ts)==len(tf)==len(set(ts))
from window import Window
selector=Window()
meta={}; A=[100,100,-50,-50];prev=[];hold=0
for t in sorted(ts):
 tr=tf[t].transform;p=tr.translation;q=tr.rotation
 yaw=float(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]);c,s=math.cos(yaw),math.sin(yaw)
 vel=[(v,w) for r,v,w in tw if t-200000000<=r<=t]
 v,w=np.mean(vel,axis=0) if vel else (0.,0.)
 goal,xy=next(((i,x) for i,(r,x) in reversed(list(enumerate(paths))) if r<=t),(-1,[]))
 bend=0.;angle=0.;lat=0.
 if xy:
  z=(np.array(xy)-[p.x,p.y])@np.array([[c,-s],[s,c]])
  i=min(np.argmin(np.linalg.norm(z,axis=1)),len(z)-2);z=z[i:]
  dist=np.r_[0,np.cumsum(np.linalg.norm(np.diff(z,axis=0),axis=1))]
  angle=math.atan2(*(z[1]-z[0])[::-1])
  sample=np.array([np.interp(min(10,dist[-1]),dist,u) for u in z.T])-z[0]
  bend=float(sample@[-math.sin(angle),math.cos(angle)])
  lat=float(sample[1])
 if stress and xy:
  # Rigidly place the recorded reference line at this scan pose with zero heading error.
  theta=yaw-angle-yaw
  ca,sa=math.cos(theta),math.sin(theta)
  xy=((np.array(xy)-xy[0])@np.array([[ca,sa],[-sa,ca]])+[p.x,p.y]).tolist()
  angle=0.;v=.6;w=0.;lat=bend;hold=0
 if abs(v)<.08 and (abs(w)>.07 or abs(angle)>.61):hold=t+500000000
 pivot=t<hold or not vel
 dx=0 if pivot else int(np.clip(round(v*15),-20,20))
 dy=0 if pivot else int(np.clip(round(w*25),-10,10))
 B=[100,100,-50+dx,-50+dy]
 def geom(turn):
  if pivot:return A
  if abs(v)<.08:return A if guard else [80,80,-40,-40]
  if abs(turn)>.1:return [80,80,-30,-40+int(math.copysign(10,turn))]
  f=40 if abs(v)<.4 else 50 if abs(v)<.9 else 60
  return [f+20,60,-20 if v>0 else -f,-30]
 turn=w
 predictive=w if abs(w)>.1 or abs(bend)<.7 or abs(angle)>.61 else math.copysign(.2,bend)
 fixed=geom(turn)
 adaptive=selector.update(t/1e9,v,w,pivot or abs(angle)>.61)
 if '--forced' in sys.argv:
  fixed=adaptive=[80,80,-40,-40] if abs(v)<.08 and not pivot else fixed
 shapes=[A,fixed,fixed,adaptive]
 meta[t]=dict(pose=[p.x,p.y,yaw,v,w],path=xy,goal=goal,angle=angle,bend=bend,lat=lat,pivot=pivot,shapes=shapes)
(dest/'frames.json').write_text(json.dumps(meta))
variants='ABCDI'
for i,j in enumerate(variants[:4]):
 with open(dest/(j+'.in'),'w') as f:
  for t,m in meta.items():print(t,*m['shapes'][i],min(i,2),file=f)
 print(k,j,Counter(tuple(m['shapes'][i]) for m in meta.values()).most_common(8),flush=True)
print('D changes',sum(m['shapes'][2]!=m['shapes'][3] for m in meta.values()),flush=True)
def subset(m,a,b):
 v=copy(m);v.width=b-a;v.row_step=v.width*v.point_step;v.data=m.data[a*m.point_step:b*m.point_step];return v
def frames():
 if k=='141441':
  ix={int(t):int(n) for t,n,a in csv.reader(open(H/'split.csv'))}
  for t,tr,r,m in streams():yield t,tr,r,m,subset(m,ix[t],m.width),subset(m,0,ix[t])
 else:
  buf={}
  for _,n,m in read(k,ground,obs,allp):
   t=ns(m)
   if t not in tf:continue
   b=buf.setdefault(t,{});b[n]=m
   if len(b)==3:
    yield t,tf[t],None,b[allp],b[ground],b[obs];del buf[t]
def globalcloud():
 if k=='141441':return next(messages('/global_laser_cloud_map'))
 fp=Path(os.environ['C'])/'w2_history_20261212/replay.py'
 spec=importlib.util.spec_from_file_location('oldmap',fp);lib=importlib.util.module_from_spec(spec);spec.loader.exec_module(lib)
 return lib.global_cloud()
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
run=k;out=dest;fault=False
cfg=(O/'frozen.yaml').read_text()
procs=[];ready={};res={};layers={}
def wait(cond,sec=8):
 end=time.monotonic()+sec
 while not cond():
  if time.monotonic()>end or any(p.poll()!=None for p in procs):raise RuntimeError((len(ready),list(res),list(layers)))
  rclpy.spin_once(node,timeout_sec=.01)
try:
 for k in (variants[::-1] if repeat else variants):
  name='startup_'+k
  p=out/(k+'.yaml');p.write_text(cfg.replace('/grid_cost_map:', '/'+name+':',1))
  cmd=[str(W/'grid_cost_map/lib/grid_cost_map/build_cost_map' if k=='I' else H/'build/build_cost_map'),'--ros-args','--params-file',str(p),'-r','__node:='+name,'-p','use_sim_time:=true','--log-level','warn']
  cmd+=['-p','enable_global_obstacle_replan:=true']
  if k=='gated':cmd+=['-p','gate_startup_history:=true']
  for src in topics+['/tf','/tf_static','/global_laser_cloud_map','/clock']:cmd+=['-r',src+':='+prefix+src]
  for topic in ['global_grid_map','global_occupancy_grid_map','local_grid_map','local_occupancy_grid_map','global_terrain_cost']:
   dest=prefix+'/'+k+'/'+topic
   cmd+=['-r','/grid_cost_map/'+topic+':='+dest]
   if topic=='global_occupancy_grid_map':node.create_subscription(OccupancyGrid,dest,lambda m,j=k:ready.update({j:m}),3)
   if topic=='local_occupancy_grid_map':node.create_subscription(OccupancyGrid,dest,lambda m,j=k:res.update({j:m}),3)
   if topic=='local_grid_map':node.create_subscription(GridMap,dest,lambda m,j=k:layers.update({j:m}),3)
  procs.append(subprocess.Popen(cmd,env=dict(os.environ,AB_GEOM=str(out/(k+'.in')),AB_BENCH=str(out/(k+'.csv'))),stdout=(out/(('fault_' if fault else '')+k+'.log')).open('w'),stderr=subprocess.STDOUT))
 wait(lambda:all(x.get_subscription_count()>=len(variants) for x in [gp,npub,cp,mp,tp,clk,ts]),15)
 k=run;dest=out
 glob=globalcloud()
 clk.publish(Clock(clock=next(read(k,allp))[2].header.stamp))
 ts.publish(TFMessage(transforms=[tr for _,_,m in read(k,'/tf_static') for tr in m.transforms]))
 mp.publish(glob)
 wait(lambda:len(ready)==len(variants),25)
 assert all(a.data==ready['A'].data for a in ready.values())
 timings=[]
 for i,(t,tr,r,m,g,o) in enumerate(frames()):
  res.clear();layers.clear();clk.publish(Clock(clock=m.header.stamp));tp.publish(TFMessage(transforms=[tr]))
  gp.publish(g);npub.publish(o)
  if r is not None:rp.publish(r)
  time.sleep(.009);before=time.monotonic();cp.publish(m)
  wait(lambda:len(res)==len(layers)==len(variants))
  assert all(ns(a)==t for a in [*res.values(),*layers.values()])
  assert res['A'].data==res['I'].data,(i,t,'installed')
  out={}
  for j,label in enumerate('ABCD'):
   a=res[label];b=layers[label];nx,ny,l,bottom=meta[t]['shapes'][j]
   assert (nx,ny)==(a.info.width,a.info.height) and abs(a.info.origin.position.x-l*.3)<1e-5 and abs(a.info.origin.position.y-bottom*.3)<1e-5
   assert b.outer_start_index==b.inner_start_index==0
   def layer(n):return np.asarray(b.data[b.layers.index(n)].data).reshape(ny,nx)[::-1,::-1]
   out[label]=np.asarray(a.data).reshape(ny,nx)
   out[label+'n']=np.stack([layer('terrain_normal_'+s) for s in 'xyz'])
   out[label+'e']=np.isfinite(layer('elevation_low'))
  if k=='141441' and 'forced' not in str(dest):assert np.array_equal(out['D'],out['A'])
  if repeat:
   with np.load(H/run/(str(t)+'.npz')) as ref:assert all(np.array_equal(ref[j],out[j]) for j in 'ABCD')
  np.savez(dest/(str(t)+'.npz'),**out)
  if i%100==0:print(k,i,flush=True)
 assert i+1==len(meta)
 print('DONE',k,i+1)
finally:
 for proc in procs:proc.terminate()
 for proc in procs:proc.wait(timeout=8)
 node.destroy_node();rclpy.shutdown()
