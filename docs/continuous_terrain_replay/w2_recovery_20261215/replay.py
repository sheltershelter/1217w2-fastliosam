from base import *
import subprocess
out=Path(__file__).resolve().parent
def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
tf={ns(m):m.transform for r,msg in load('tf')for m in msg.transforms if m.child_frame_id=='veh'}
gm={ns(m):m for r,m in gr}
rr=[];lines=[]
def compare(i,kind,r,grid,pivot,aim):
 tr=tf.get(ns(grid))
 if not tr:return
 p=tr.translation;ga=yaw(tr.rotation)
 s=pos(r);phi=yaw(s.orientation)
 R=np.array([[math.cos(ga),math.sin(ga)],[-math.sin(ga),math.cos(ga)]])
 v=R@(pivot-[p.x,p.y]);current=R@(xy(s)-[p.x,p.y])
 assert (grid.info.origin.position.x,grid.info.origin.position.y)==(-15,-15)
 lines.append(' '.join(map(str,[*v,math.remainder(phi-ga,math.tau),math.remainder(aim-phi,math.tau),*current,grid.info.resolution,*grid.data])))
 rr.append([i,kind,fmt(r),fmt(ts(grid.header.stamp)),round(wrap(aim-phi),2),round(np.linalg.norm(v-current),4)])
for i,t,end,g in groups():
 if i not in (8,9): continue
 lease=[(r,m) for r,m in modes if m.goal_stamp==g.header.stamp and m.mode==3]
 a=lease[-1][1].ndt_pose
 abort=next(ts(m.stamp)for _,m in load('rosout') if 'Start alignment aborted' in m.msg and t<=ts(m.stamp)<end)
 for j,(r,u) in enumerate(subset(modes,abort, min(end,abort+15))):
  rx,grid=last(gr,r)
  if ns(grid) not in tf:continue
  compare(i,j,r,grid,xy(a.pose),yaw(a.pose.orientation))
  z=last(wheel,r)[1]; q=last(nd,r)[1]
  rr[-1]+=[r,ns(grid),ns(q),*xy(q.pose),yaw(q.pose.orientation),z.twist.linear.x,z.twist.angular.z,1000*(r-ts(grid.header.stamp)),1000*(r-ts(q.header.stamp)),1000*(r-ts(z.header.stamp))]
ans=subprocess.run([H/'probe'],text=True,input='\n'.join(lines)+'\n',capture_output=True,check=True).stdout.splitlines()
from collections import deque
for i in (8,9):
 batch=[(row,int(line.split()[1]))for row,line in zip(rr,ans,strict=True)if row[0]==i]
 stopped=deque(maxlen=3);first=lastgrid=0;paused=None;resume=None
 for row,clear in batch:
  r,grid,z,x,y,phi,v,w,ma,na,wa=row[6:]
  age=max(ma,na)<=500 and wa<250
  if not clear or not age:
   if paused is None:paused=r
   first=lastgrid=0;stopped.clear()
  elif paused is not None and grid>paused*1e9:
   if grid-lastgrid>250000000:first=grid
   lastgrid=grid
   if abs(v)>.10 or abs(w)>.10 or z<=paused*1e9:stopped.clear()
   elif not stopped or z>stopped[-1][0]:
    if stopped and z-stopped[-1][0]>250000000:stopped.clear()
    stopped.append((z,x,y,phi))
    if resume is None and len(stopped)==3 and grid-first>=1500000000 and all(math.hypot(a[1]-b[1],a[2]-b[2])<=.10 and abs(math.remainder(a[3]-b[3],math.tau))<=.02 for a in stopped for b in stopped):resume=r
  row.extend([clear,int(age)])
 print(i,'first tick',batch[0][0][2], 'grid ndt wheel age',np.round(batch[0][0][14:17],2),'sweep',batch[0][1],'first interruption',fmt(paused),'first stable window ends',fmt(resume)if resume else None,'wait seconds',round(resume-paused,3) if resume else None)
with (out/'samples.csv').open('w')as f:
 w=csv.writer(f,lineterminator='\n');w.writerow('goal tick time grid remaining_deg drift_m unix grid_ns ndt_ns x y yaw wheel_v wheel_w map_age_ms ndt_age_ms wheel_age_ms sweep age_ok'.split());w.writerows(rr)
