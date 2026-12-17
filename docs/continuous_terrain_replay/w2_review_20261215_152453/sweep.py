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
 vals=[(r,m) for r,m in modes if m.goal_stamp==g.header.stamp and m.mode==3]
 for r,m in vals:
  a=m.ndt_pose
  compare(i,'authorized',r,gm[ns(a)],xy(a.pose),yaw(a.pose.orientation))
 if i not in (2,8,9):continue
 r0,path=next((r,m) for r,m in paths if m.header.stamp==g.header.stamp and len(m.poses)>1)
 u=xy(path.poses[1].pose)-xy(path.poses[0].pose)
 aim=math.atan2(u[1],u[0])
 for r,grid in subset(gr,r0 if i==2 else vals[-1][0]+.1,end):
  if r<nd[0][0]:continue
  compare(i,'waiting' if i==2 else 'hypothetical_restart',r,grid,xy(pos(r)),aim)
ans=subprocess.run([H/'probe'],text=True,input='\n'.join(lines)+'\n',capture_output=True,check=True).stdout.splitlines()
with (out/'sweeps.csv').open('w')as f:
 w=csv.writer(f,lineterminator='\n');w.writerow('goal kind at grid_stamp angle_deg drift_m old20 current first_step disk cx cy unknown clear high'.split())
 for row,line in zip(rr,ans,strict=True):
  row.extend(map(float,line.split()));w.writerow(row)
print(Counter((row[0],row[1],row[6],row[7])for row in rr))
for i in [2,8,9]:
 a=[row for row in rr if row[0]==i and row[1]!='authorized']
 print(i,a[0],Counter((row[8],row[9],row[12],row[13],row[14])for row in a).most_common(4))
