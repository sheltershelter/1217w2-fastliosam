from base import *
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid
import struct
from scipy.spatial.transform import Rotation
out=Path(__file__).parent
dbs=sorted(Path('bags/W2_navigation_20261216_155624').glob('*.db3'),key=lambda t:int(t.stem.split('_')[-1]))
def msg(topic,typ,a=0,b=2000000000):
 for p in dbs:
  with sqlite3.connect(p.resolve().as_uri()+'?mode=ro',uri=True) as db:
   for r,data in db.execute("select timestamp,"+('data' if typ else 'substr(data,1,12)')+" from messages where timestamp between ? and ? and topic_id=(select id from topics where name=?) order by timestamp",(int(a*1e9),int(b*1e9),topic)):
    if typ:yield r/1e9,deserialize_message(data,typ)
    else:
     sec,ns=struct.unpack('<II',data[4:12]);yield r/1e9,sec+ns/1e9
from scipy.ndimage import distance_transform_edt
_,g=next(msg('/grid_cost_map/global_occupancy_grid_map',OccupancyGrid))
a=np.array(g.data).reshape(g.info.height,-1)
p=xy(g.info.origin);res=g.info.resolution
print(p,res,a.shape)
dist=distance_transform_edt(a!=-1)*res
t=goals[3][0]
q=xy(pos(t));phi=yaw(pos(t).orientation)
R=np.array([[math.cos(phi),-math.sin(phi)],[math.sin(phi),math.cos(phi)]])
ids=np.argwhere(a==-1)[:,::-1];d=(ids+.5)*res+p-q
print('yaw',np.degrees(phi),'xy',q,'cell',(q-p)/res)
for k in np.argsort(np.linalg.norm(d,axis=1))[:5]:print(ids[k],(d[k]+q).round(3),(d[k]@R).round(3))
for i,t,e,goal in groups():
 pts=np.array([xy(m.pose) for r,m in subset(nd,t,e)])
 x,y=((pts-p)/res).astype(int).T
 v=dist[y,x]
 print(i,'min',v.min(),'under',sum(v<.65),'first',next((fmt(r) for (r,m),z in zip(subset(nd,t,e),v) if z<.65),None))
 if i==3:
  for r,m in subset(paths,t,e):
   if m.poses:
    pts=np.array([xy(s.pose) for s in m.poses]);x,y=((pts-p)/res).astype(int).T
    print(fmt(r),'route',dist[y,x].min(),'first',pts[0].round(3),'nearest to stop',np.linalg.norm(pts-q,axis=1).min())
for key,arr in [('wheel',wheel),('ndt',nd),('grid',gr)]:
 dt=np.diff([r for r,m in arr]);k=dt.argmax();print(key,fmt(arr[k][0]),fmt(arr[k+1][0]),dt[k])
for t,m in load('chassis/state'):
 j=json.loads(m.data)
 if j['state']=='STATUS_TIMEOUT': print(fmt(t),j if fmt(t).endswith('05.467') else '',last(cmd,t)[1].linear.x,round(t-last(wheel,t)[0],3))
t,route=[(r,m) for r,m in paths if len(m.poses)==43][-1]
points=np.array([xy(s.pose) for s in route.poses]);u=points[:-1];v=np.diff(points,axis=0)
def dev(pts):
 delta=pts[:,None,:]-u[None,:,:]
 frac=np.clip((delta*v).sum(2)/np.maximum((v*v).sum(1),1e-10),0,1)
 return np.linalg.norm(delta-frac[:,:,None]*v,axis=2).min(1)
def clearance(pts):
 x,y=((pts-p)/res).astype(int).T
 return dist[y,x]
print('segment min',clearance(np.vstack([u+f*v for f in np.linspace(0,1,101)])).min())
curves=load('local_planning/curve_profiled_path')
for r,m in subset(curves,t,t+11.4):
 route=m.trajectory.path
 if not route.poses:continue
 pts=np.array([xy(s.pose) for s in route.poses])
 if clearance(pts).min()<.65:
  candidate=pts.copy()
  print('first local',fmt(r),route.header.frame_id,pts[0],pts[clearance(pts).argmin()],clearance(pts).min(),dev(pts).max());break
for r,m in subset(nd,t,t+12)[::10]:
 pts=np.array([xy(m.pose)])
 print(fmt(r),pts.round(2),round(clearance(pts)[0],3),round(dev(pts)[0],3),round(last(wheel,r)[1].twist.linear.x,3))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11})
fig,ax=plt.subplots(figsize=(11,6))
ax.imshow(np.where(a==-1,2,np.where(dist<.65,1,0)),origin='lower',extent=[p[0],p[0]+res*a.shape[1],p[1],p[1]+res*a.shape[0]],cmap=ListedColormap(['#fafafa','#ffe3b9','#596170']),interpolation='nearest')
actual=np.array([xy(m.pose) for r,m in subset(nd,t,t+13)])
for l,c,style,name in [(points,'#1765ba','-','全局重规划路线'),(candidate,'#b34890','--','局部轨迹 16:01:00.613'),(actual,'#008371','-','NDT 实际轨迹')]:
 ax.plot(*l.T,style,color=c,lw=2.6,label=name)
ax.scatter(*q,s=100,c='#b71d35',edgecolor='white',zorder=9)
ax.annotate('停车点  (11.30, -0.35)',q,(11.55,-1.03),arrowprops=dict(arrowstyle='->'),weight='bold')
ax.set(xlim=(7.3,13.9),ylim=(-1.65,2.1),xlabel='地图 X（米）',ylabel='地图 Y（米）')
ax.set_title('W2 目标 3   |   局部轨迹进入全局起点净空不足区域',loc='left',weight='bold',pad=14)
ax.legend(handles=[*ax.lines,Patch(color='#596170',label='全局未知格'),Patch(color='#ffe3b9',label='距未知格 < 0.65 m（格心）')],loc='upper center',bbox_to_anchor=(.5,-.16),ncol=3,fontsize=10)
fig.savefig(out/'route.png',dpi=145,bbox_inches='tight')
