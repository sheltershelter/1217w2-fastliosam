from base import *
out=Path(__file__).resolve().parent
def save(file,header,rows):
 with (out/file).open('w')as f:
  w=csv.writer(f,lineterminator='\n');w.writerow(header.split());w.writerows(rows)
def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
odom={ns(m):m.twist.twist.linear.x for r,m in load('odom_by_imu_gnss')}
ti=js('tracking/input_timing')
tf=[(r,v)for r,msg in load('tf')for v in msg.transforms if v.child_frame_id=='veh']
by={ns(m):m.transform for r,m in tf}
def clear(m):
 a=np.asarray(m.data);return int(np.count_nonzero((a>=0)&(a<=50)))
runs=[];stale=[];aborts=[];events=[];recover=[]
curves=load('local_planning/curve_profiled_path')
logs=sorted((ts(m.stamp),m.name,m.msg) for r,m in load('rosout') if m.name in ('global_planning','local_planning')and any(s in m.msg for s in ['alignment','Alignment','route','corridor','Frenet rejected','Replanned','heading became invalid']))
for i,t,end,g in groups():
 s=subset(met,t,end)
 p=[len(m.poses)for r,m in paths if m.header.stamp==g.header.stamp]
 arrived=[r for r,m in s if m['state']=='REACHED']
 vals=[(r,m)for r,m in modes if m.goal_stamp==g.header.stamp and m.mode==3]
 v=subset(wheel,t,end)
 dist=sum(abs(a.twist.linear.x)*(r2-r1)for (r1,a),(r2,b)in zip(v,v[1:]))
 q=[abs(x['lateral_error_m']) for r,x in s if x['state']=='TRACKING' and not x['start_alignment'] and x['lateral_error_m'] is not None]
 a0=yaw(pos(t).orientation)
 for r,n,msg in logs:
  if not t<=r<end:continue
  events.append([i,fmt(r),n,msg])
  if 'Start alignment aborted' not in msg:continue
  row=[i,fmt(r)]
  for arr in [nd,gr]:
   rx,m=last(arr,r);rx2,m2=next((r2,x)for r2,x in arr if r2>r)
   row.extend([round((r-ts(m.header.stamp))*1000,4),round((rx2-r)*1000,3)])
  row.append(clear(m2))
  row.extend([last(wheel,r)[1].twist.linear.x,round(end-r,3)])
  aborts.append(row)
  for rx,m in subset(gr,r,end):
   recover.append([i,fmt(rx),fmt(ts(m.header.stamp)),clear(m)])
 for r,x in s:
  if 'sweep map' not in x['stop_reason']:continue
  tr,tm=min(subset(ti,r-.04,r+.04),key=lambda a:abs(r-a[0]))
  o=odom[tm['odom_last_stamp_ns']]
  mr,m=last(modes,r);u=last(tf,r)[1];c=u.transform.translation;k=by[ns(m.ndt_pose)]
  stale.append([i,fmt(r),round(o,6),last(wheel,r)[1].twist.linear.x,*np.round([(r-mr)*1e3,(r-ts(m.ndt_pose.header.stamp))*1e3,(r-ts(u.header.stamp))*1e3,(r-ts(last(nd,r)[1].header.stamp))*1e3],2),*np.round([np.linalg.norm([c.x-p.x,c.y-p.y])for p in [m.ndt_pose.pose.position,k.translation]],5)])
 turn=['','','','','']
 if vals:
  z,a=vals[0];e=vals[-1][0]+.10;aim=yaw(a.ndt_pose.pose.orientation);a0=yaw(pos(z).orientation)
  turn=[fmt(z),round(e-z,3),round(wrap(aim-a0),2),round(wrap(yaw(pos(e).orientation)-a0),2),round(wrap(aim-yaw(pos(e).orientation)),2)]
 runs.append([i,fmt(t),*xy(g.pose).round(3),'|'.join(map(str,p)),len(vals),*turn,fmt(arrived[0]) if arrived else '',round(np.linalg.norm(xy(pos(end))-xy(g.pose)),2),round(dist,2),max(abs(m.angular.z)for r,m in subset(cmd,t,end)),round(max(q),3) if q else '',sum(m.slow_curve for r,m in subset(curves,t,end)),sum('sweep map' in x['stop_reason'] for r,x in s)])
save('goals.csv','goal time target_x target_y route_points permits first_permit lease_span_est_s initial_deg delta_deg remaining_deg reached end_distance_m odometric_travel_m peak_cmd_w peak_lateral_error_m slow_frames stale_cycles',runs)
save('tracker.csv','goal time ins_speed wheel_speed permit_age_ms map_age_ms tf_age_ms ndt_age_ms pivot_drift_m checked_pose_gap_m',stale)
save('abort.csv','goal log_stamp ndt_age_ms next_ndt_delay_ms map_age_ms next_grid_delay_ms next_grid_low_cost_cells wheel_speed until_goal_change_s',aborts)
save('events.csv','goal time node message',events)
save('recovery.csv','goal receipt stamp low_cost_cells',recover)
print(Counter((j['state'],j['connected'],j['fault_code'],j['limited'])for _,m in load('chassis/state')for j in [json.loads(m.data)]))
print(Counter((m.slow_curve,bool(m.trajectory.path.poses)) for r,m in curves))
for i in (8,9):
 v=[x[-1]for x in recover if x[0]==i];print(i,len(v),np.median(v),Counter(x for x in v if x<150))
