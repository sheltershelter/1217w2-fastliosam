import numpy as np
from scipy.spatial.transform import Rotation
from scipy import ndimage as nd
src='/home/shelter/fastlio_dynamic/runs/map-20261217-120908-6xvklpft'
kf=src+'/RESULTS/KEY_FRAMES'
t=np.loadtxt(kf+'/keyframe_pose.txt')
path=t[:,1:4]+Rotation.from_euler('xyz',t[:,4:]).apply([.1273,0,-.2511666667])
s=np.r_[0,np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1).cumsum()]
ss=np.arange(.01,s[-1],.02)
xy=np.array([np.interp(ss,s,u) for u in path.T]).T
with open(kf+'/global.pcd','rb') as f:
 while not f.readline().startswith(b'DATA'):pass
 X,Y,Z,_=np.fromfile(f,'<f4').reshape(-1,4).T
r=.2
x,y=np.floor(np.minimum([X.min(),Y.min()],xy[:,:2].min(0)-10))-2
w,h=np.ceil((np.maximum([X.max(),Y.max()],xy[:,:2].max(0)+10)+2-[x,y])/r).astype(int)
a=np.zeros((h,w),'i1')
m=dict(xy=np.array([x,y]),frame='map')
i,j=np.floor((xy[:,:2]-[x,y])/r).astype(int).T
idx=((Y-y)/r).astype(int)*w+((X-x)/r).astype(int)
lo=np.full(a.size,np.inf);np.minimum.at(lo,idx,Z)
