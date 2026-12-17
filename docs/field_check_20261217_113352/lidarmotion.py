import numpy as np,sqlite3,glob,concurrent.futures
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
from sensor_msgs.msg import PointCloud2
from rclpy.serialization import deserialize_message
t=1797478432.500868805
r=np.load('field.npz')['rawstate'];u=r[:,0]-t;w=cumulative_trapezoid(-r[:,15],u,initial=0)
files=sorted(glob.glob('/home/shelter/data/bags/field_20261217_113352/*.db3'),key=lambda x:int(x.split('_')[-1][:-4]))
def compute(start):
 prev=None;res=[]
 for fi in files:
  c=sqlite3.connect('file:'+fi+'?mode=ro&immutable=1',uri=True)
  for d, in c.execute("select data from messages where topic_id=(select id from topics where name='/rslidar_points_fairy') and timestamp between ? and ? order by timestamp",(int((t+start)*1e9),int((t+start+9)*1e9))):
   m=deserialize_message(d,PointCloud2)
   a=np.frombuffer(m.data,dtype=[('xyz','<f4',(3,)),('b','V6'),('t','<f8')])
   pts=a['xyz'].astype(float);ts=a['t']-t
   dist=np.sum(pts**2,axis=1);mask=(dist>4)&(dist<225);tm=.5*(ts.max()+ts.min())
   sec=np.clip(((ts-tm+.05)*40).astype(int),0,3)
   frames=[]
   for j in range(4):
    inds=np.where(mask&(sec==j))[0]
    frames.append((pts[inds],ts[inds]))
    if prev is None or len(inds)<350 or len(prev[j][0])<350:continue
    q,to=prev[j];tree=cKDTree(q[::2]);sub=inds[::max(1,len(inds)//650)];p=pts[sub];x=p.copy()
    for _ in range(6):
     ds,idx=tree.query(x);good=ds<np.percentile(ds,78);y=q[::2][idx[good]];h=p[good];U,_,V=np.linalg.svd((h-h.mean(0)).T@(y-y.mean(0)));R=U@V
     if np.linalg.det(R)<0:break
     x=(p-h.mean(0))@R+y.mean(0)
    if np.linalg.det(R)>0:res.append([to[::2][idx[good]].mean(),ts[sub][good].mean(),Rotation.from_matrix(R.T).as_rotvec()[1],j])
   prev=frames
  c.close()
 a,b,y,j=np.array(res).T
 def score(delta):return np.corrcoef(np.interp(b+delta,u,w)-np.interp(a+delta,u,w),y)[0,1]
 shifts=np.arange(-100,101,2);scores=np.array([score(z*.001) for z in shifts]);k=scores.argmax()
 return start,len(a),shifts[k],round(scores[k],3),round(score(0),3)
with concurrent.futures.ProcessPoolExecutor(5) as ex:
 for row in ex.map(compute,[28,66,114,183,213,264,355,400,461,514]):print(*row,flush=True)
