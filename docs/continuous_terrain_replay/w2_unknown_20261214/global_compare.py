from pathlib import Path
import numpy as np,sqlite3
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from rclpy.serialization import deserialize_message as de
clouds=[];grids=[];orig=[];pts=[]
for folder,pattern in [(Path.home()/'bags_tmp/w2_align_20261211_1608','*11-26*'),(Path('bags/W2_navigation_20261214_141441'),'*140126*')]:
 db=sqlite3.connect(sorted(folder.glob('*.db3'))[0].resolve().as_uri()+'?mode=ro',uri=True)
 def read(n):return (b for b, in db.execute('select data from messages where topic_id=(select id from topics where name=?) order by timestamp',(n,)))
 m=de(next(read('/grid_cost_map/global_occupancy_grid_map')),OccupancyGrid)
 if not grids:
  for b in read('/ndt_out/ndt_pose'):
   q=de(b,PoseStamped).pose.position;pts.append([q.x,q.y])
 a=np.loadtxt(next(Path('src/map').glob(pattern+'/*.pcd')),skiprows=11)[:,:3];clouds.append(a)
 o=np.array([m.info.origin.position.x,m.info.origin.position.y]);orig.append(o)
 g=np.array(m.data).reshape(m.info.height,m.info.width);grids.append(g)
 h=np.zeros_like(g,dtype=int);np.add.at(h,tuple(np.floor((a[:,:2]-o)/.2).astype(int).T[::-1]),1)
 print(pattern,'points,hit,multi,known_without_hit,unknown_with_hit,unknown,known',len(a),(h>0).sum(),(h>1).sum(),((g>=0)&(h==0)).sum(),((g<0)&(h>0)).sum(),(g<0).sum(),(g>=0).sum())
def tf(x,p):
 t=np.deg2rad(p[2]);c,s=np.cos(t),np.sin(t)
 return x@np.array([[c,s],[-s,c]])+p[:2]
a,b=[x[x[:,2]>1.5,:2] for x in clouds];tree=cKDTree(b);sample=a[::24]
def score(p):return np.minimum(tree.query(tf(sample,p),distance_upper_bound=1)[0],1).mean()
p=minimize(score,[-2.8,0,0],method='Powell',tol=1e-5).x
print('old to new',p,'residual',np.percentile(tree.query(tf(a,p))[0],[25,50,75,90]))
pts=np.array(pts);print('old poses',pts.shape,pts.min(0),pts.max(0))
y,x=np.indices(grids[0].shape);z=orig[0]+.2*(np.c_[x.ravel(),y.ravel()]+.5)
dist=cKDTree(pts).query(z)[0]
for shift in [[0,0],[.2,0],[-.2,0],[0,.2],[0,-.2]]:
 u,v=np.floor((tf(z,p)+shift-orig[1])/.2).astype(int).T
 valid=(u>=0)&(v>=0)&(u<grids[1].shape[1])&(v<grids[1].shape[0])
 for r in [1.5,3,5,1000]:
  mask=valid&(dist<=r)
  old=grids[0].ravel()[mask];new=grids[1][v[mask],u[mask]]
  if shift==[0,0]:
   print('radius',r,'old,new >50', (old>50).sum(),(new>50).sum(),'unknown to 0-50,51-100',((old<0)&(new>=0)&(new<=50)).sum(),((old<0)&(new>50)).sum())
  print(shift,r,len(old),*(int((g<0).sum()) for g in [old,new]),'unknown->known,known->unknown',((old<0)&(new>=0)).sum(),((old>=0)&(new<0)).sum())
