from cells import *
import subprocess,re
out=Path(__file__).resolve().parent/tag
out.mkdir(exist_ok=True)
focus={"151545":[4848,4948,5048,4849,4949,5049],"151323":[4948,5048],"150218":[5051,5151,5050,5150]}[tag]
def dump(file,rows):
 with (out/file).open('w') as f:
  w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n');w.writeheader();w.writerows(rows)
goals=d['/move_base_simple/goal']
maps=d['/grid_cost_map/local_occupancy_grid_map']
ndts=d['/ndt_out/ndt_pose']
runs=[];lines=[];checks=[]
for i,(t,g) in enumerate(goals,1):
 end=goals[i][0] if i<len(goals) else maps[-1][0]+.1
 paths=[(r,m) for r,m in d['/global_planning/path'] if m.header.stamp==g.header.stamp and m.poses]
 modes=[(ts(m.issued_at),m) for r,m in d['/local_planning/navigation_fallback'] if m.goal_stamp==g.header.stamp]
 turns=[(r,m) for r,m in modes if m.mode==3]
 states=Counter(m.data for _,m in subset(d['/tracking/state'],t,end))
 start=stop=None
 if turns:
  start,permit=turns[0];stop=next(s for s,m in modes if s>turns[-1][0] and m.mode!=3)
  aim=yaw(permit.ndt_pose.pose.orientation)
  p=permit.ndt_pose.pose.position
  pivot=np.array([p.x,p.y])
  angle=lambda r:yaw(last(ndts,r)[1].pose.orientation)
  a,b=angle(start),angle(stop)
  speeds=[m.twist.angular.z for r,m in subset(d['/chassis/measured_twist'],start,stop)]
  cmds=[m.angular.z for r,m in subset(d['/cmd_vel'],start,stop)]
  off=lambda r:math.hypot(last(ndts,r)[1].pose.position.x-p.x,last(ndts,r)[1].pose.position.y-p.y)
  print(i,fmt(start),fmt(stop),round(stop-start,3),len(turns),np.round([wrap(a),wrap(b),wrap(aim),wrap(aim-a),wrap(aim-b),off(stop),max(cmds,key=abs),max(speeds,key=abs)],4))
 runs.append(dict(goal=i,time=fmt(t),paths='|'.join(str(len(m.poses)) for _,m in paths),permits=len(turns),start=fmt(start) if turns else '',stop=fmt(stop) if turns else '',turn_deg=round(wrap(b-a),3) if turns else '',remaining_deg=round(wrap(aim-b),3) if turns else '',offset_m=round(off(stop),4) if turns else '',peak_cmd_w=max(cmds,key=abs) if turns else '',peak_meas_w=max(speeds,key=abs) if turns else '',peak_abs_cmd_w=round(max([abs(m.angular.z) for _,m in subset(d["/cmd_vel"],t,end)]+[0]),4),states=json.dumps(states)))
 if not paths or (not turns and i not in {'150218':(7,8),'151323':(2,3),'151545':(1,2)}[tag]):continue
 if not turns:
  p,q=[m.pose.position for m in paths[0][1].poses[:2]]
  aim=math.atan2(q.y-p.y,q.x-p.x)
 def check(rx,m,grid,why):
  tr=tf.get(ns(grid))
  if tr is None:return
  z=tr.translation;ga=yaw(tr.rotation)
  pos=m.pose.position;loc=np.array([pos.x,pos.y])
  R=np.array([[math.cos(ga),math.sin(ga)],[-math.sin(ga),math.cos(ga)]])
  pivot_veh=R@((pivot if turns else loc)-[z.x,z.y])
  now=R@(loc-[z.x,z.y]);phi=yaw(m.pose.orientation)
  geo=[*pivot_veh,math.remainder(phi-ga,math.tau),math.remainder(aim-phi,math.tau),*now,grid.info.resolution]
  lines.append(' '.join(map(str,geo+list(grid.data))))
  checks.append(dict(goal=i,reason=why,tick=fmt(rx),grid=fmt(ts(grid.header.stamp)),ndt=fmt(ts(m.header.stamp)),offset_grid=round(np.linalg.norm(pivot_veh),5),angle_deg=round(wrap(aim-phi),3),cells='|'.join(str(grid.data[k]) for k in focus)))
 bystamp={ns(m):m for _,m in maps}
 for r,auth in turns:check(r,last(ndts,r)[1],bystamp[ns(auth.ndt_pose)],'authorized')
 for _,msg in d['/rosout']:
  r=ts(msg.stamp)
  if not t<=r<end:continue
  if 'Alignment sweep blocked' not in msg.msg:continue
  target=float(re.search('pivot_offset=([0-9.]+)',msg.msg)[1])
  m=last(ndts,r)[1]
  matches=[]
  for _,grid in reversed(subset(maps,r-.35,r)):
   if ns(grid) not in tf:continue
   p=tf[ns(grid)].translation;center=pivot if turns else [m.pose.position.x,m.pose.position.y]
   gap=abs(target-math.hypot(center[0]-p.x,center[1]-p.y))
   matches.append((gap,grid))
  if not matches:continue
  diff,grid=min(matches,key=lambda z:z[0])
  check(r,m,grid,'logged' if diff<=.00051 else 'approx')
 if not turns:
  for r,gr in subset(maps,paths[0][0],end):
   if ns(gr) in tf:check(r,last(ndts,r)[1],gr,'map_snapshot')
res=subprocess.run([H/'probe',tag],input='\n'.join(lines)+'\n',text=True,capture_output=True,check=True)
for row,line in zip(checks,res.stdout.splitlines(),strict=True):
 row.update(zip('pass skip_ratio restore_A restore_B restore_both first_step quadrant disk_x disk_y unknown clear high'.split(),line.split()))
 if row['reason'] in ('logged','approx'): print(*row.values())
print(Counter((r['goal'],r['reason'],r['pass'],r['skip_ratio']) for r in checks))
dump('goals.csv',runs);dump('checks.csv',checks)
