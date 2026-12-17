from base import *
odom={round(ts(m.header.stamp)*1e6):m.twist.twist.linear.x for r,m in load('odom_by_imu_gnss')}
ti=js('tracking/input_timing')
tf=[(r,v)for r,msg in load('tf')for v in msg.transforms if v.child_frame_id=='veh']
def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
by={ns(m):m.transform for r,m in tf}
for i,t,end,g in groups():
 vals=[(r,m)for r,m in modes if m.goal_stamp==g.header.stamp and m.mode==3]
 if not vals:continue
 z,a=vals[0];e=vals[-1][0]+.1
 print('goal',i,fmt(z),fmt(e),round(wrap(yaw(a.ndt_pose.pose.orientation)-yaw(pos(z).orientation)),2),round(wrap(yaw(pos(e).orientation)-yaw(pos(z).orientation)),2),'end err',round(wrap(yaw(a.ndt_pose.pose.orientation)-yaw(pos(e).orientation)),2),'maxdrift',round(max(np.linalg.norm(xy(p.pose)-xy(a.ndt_pose.pose))for r,p in subset(nd,z-.35,e)),3),'maxW',round(max([abs(p.twist.angular.z) for r,p in subset(wheel,z,e)]or[0]),3))
 for r,x in subset(met,t,end):
  if 'sweep map' not in x['stop_reason']:continue
  tr,tm=min(subset(ti,r-.04,r+.04),key=lambda a:abs(r-a[0]))
  o=odom.get(round(tm['odom_last_stamp_ns']/1e3),-1)
  mr,m=last(modes,r);u=last(tf,r)[1];c=u.transform.translation
  k=by.get(ns(m.ndt_pose))
  if not k:print('no tf',fmt(r),mr,m.mode);continue
  print(fmt(r),'odom',round(o,3),'ages ms',np.round([(r-mr)*1e3,(r-ts(m.ndt_pose.header.stamp))*1e3,(r-ts(u.header.stamp))*1e3,(r-ts(last(nd,r)[1].header.stamp))*1e3],1),'gaps',np.round([np.linalg.norm([c.x-p.x,c.y-p.y])for p in [m.ndt_pose.pose.position,k.translation]],3))
print('chassis',Counter((j['state'],j['connected'],j['fault_code'],j['limited'])for _,m in load('chassis/state')for j in [json.loads(m.data)]))
for name,seq in [('map',gr),('ndt',nd),('tf',tf)]:
 ages=np.array([r-ts(m.header.stamp) for r,m in seq])*1e3
 gaps=np.diff([r for r,m in seq])*1e3
 print(name,'rx ages and gaps p50,95,99,max',np.percentile(ages,[50,95,99,100]),np.percentile(gaps,[50,95,99,100]))
for name in ['tracking','local_planning']:
 b=js(name+'/input_timing')
 for k in ['loop_gap_ms','spin_ms','compute_ms','work_ms']:
  a=np.array([m[k]for r,m in b]);print(name,k,np.round(np.percentile(a,[50,95,99,100]),2),fmt(b[np.argmax(a)][0]))
curves=load('local_planning/curve_profiled_path')
print('slow',Counter((m.slow_curve, bool(m.trajectory.path.poses))for _,m in curves))
for i,t,end,g in groups():
 m=[x for r,x in subset(met,t,end)if x['state']=='TRACKING' and not x['start_alignment']]
 if not m:continue
 print(i,len(m),Counter(a for x in m for a in x['limit_reasons']).most_common(6), 'err',np.round(np.percentile([abs(x['lateral_error_m'])for x in m if x['lateral_error_m']!=None],[50,95,100]),3),'dist',round(sum(abs(a.twist.linear.x)*(v-u) for (u,a),(v,b) in zip(subset(wheel,t,end),subset(wheel,t,end)[1:])),2))
