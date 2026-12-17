from data import *
from pathlib import Path
from scipy.spatial import cKDTree
import csv
root=Path('terrain9')
g=np.load('terrain8/ref.npz')['grid']
l=np.load('terrain7/layers.npz')
yy,xx=np.where((g==100)|(g<0))
tree=cKDTree(np.c_[x+(xx+.5)*r,y+(yy+.5)*r])
q=xy[2250,:2]
print('45 point',q)
for name in ['hard','positive','neg_obs','vertical']:
 yy,xx=np.where(l[name])
 coords=np.c_[x+(xx+.5)*r,y+(yy+.5)*r]
 u=np.argmin(np.linalg.norm(coords-q,axis=1))
 print(name,coords[u],round(np.linalg.norm(coords[u]-q),3))
with open(root/'routes.csv','w') as f:
 wr=csv.writer(f);wr.writerow(['case','start','end','len','three_circle_lower_m','rough_mm'])
 for file in sorted(root.glob('*_*.npy')):
  if file.stem[0] in "egv":
   grid=np.load(root/("edge.npz" if file.stem[0]=="e" else "guard.npz" if file.stem[0]=="g" else "vote.npz"))["grid"]
  else:grid=g
  blocked=(grid==100)|(grid<0)
  rows,cols=np.where(blocked&~nd.binary_erosion(blocked,border_value=1))
  tree=cKDTree(np.c_[x+(cols+.5)*r,y+(rows+.5)*r])
  pts=np.load(file)
  v=np.diff(pts,axis=0)
  ds=np.linalg.norm(v,axis=1)
  u=v/np.maximum(ds[:,None],1e-9)
  pv=np.vstack([np.linspace(p,p+b,max(2,int(np.ceil(d/.02))+1)) for p,b,d in zip(pts,v,ds)])
  heading=np.repeat(u,np.maximum(2,np.ceil(ds/.02).astype(int)+1),axis=0)
  m=min(tree.query(pv+off*heading)[0].min() for off in [-.12,0,.325])-.30-r/np.sqrt(2)
  ix,jy=np.floor((pv-[x,y])/r).astype(int).T
  wr.writerow([*file.stem.split('_'),round(ds.sum(),3),round(m,3),round(1000*np.nanmean(l['roughness'][jy,ix]),2)])
b=np.loadtxt('../../height_abcd/B/trajectory_map.csv',delimiter=',',skiprows=1)
time=b[:,0]-1797472827.2046192
rot=Rotation.from_quat(b[:,4:8])
pos=b[:,1:4]+rot.apply([.1273,0,-.2511666667])
angles=rot.as_euler('xyz',degrees=True)
# velocity via one second baseline
speed=np.linalg.norm(pos[10:,:2]-pos[:-10,:2],axis=1)/(time[10:]-time[:-10])
for lo,up in [(175,580),(515,519)]:
 mask=(time[5:-5]>=lo)&(time[5:-5]<up)
 print(lo,up,'speed p50,95,max',np.percentile(speed[mask],[50,95,100]).round(3),'roll pitch abs p95,max',np.percentile(abs(angles[5:-5,:2][mask]),[95,100],axis=0).round(2))
