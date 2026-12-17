import numpy as np
from scipy.spatial.transform import Rotation
from scipy import ndimage as nd
src='../../height_abcd/B'
t=np.loadtxt(src+'/keyframe_pose.txt')
path=t[:,1:4]+Rotation.from_euler('xyz',t[:,4:]).apply([.1273,0,-.2511666667])
s=np.r_[0,np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1).cumsum()]
ss=np.arange(.01,s[-1],.02)
xy=np.array([np.interp(ss,s,u) for u in path.T]).T
m=np.load('../B/processed_map.npz');a=m['grid'];r=float(m['res']);x,y=m['xy'];h,w=a.shape
i,j=np.floor((xy[:,:2]-[x,y])/r).astype(int).T
with open(src+'/global.pcd','rb') as f:
 while not f.readline().startswith(b'DATA'):pass
 X,Y,Z,_=np.fromfile(f,'<f4').reshape(-1,4).T
idx=((Y-y)/.2).astype(int)*w+((X-x)/.2).astype(int)
lo=np.full(a.size,np.inf);np.minimum.at(lo,idx,Z)
dz=Z-lo[idx]
def count(l,u):return np.bincount(idx[(dz>=l)&(dz<u)],minlength=a.size).reshape(a.shape)
high=count(.8,100);mid=count(.15,.8);low=count(.06,.15);ground=count(0,.06)
if __name__=='__main__':
 from scipy.spatial import cKDTree
 dist,k=cKDTree(xy[:,:2]).query(np.c_[X,Y],distance_upper_bound=.50)
 for mask in [dist<.5,(dist<.5)&(X>34)&(X<38)&(Y>30)&(Y<48)]:
  z=Z[mask]-xy[k[mask],2]
  print(len(z),np.percentile(z,[0,5,20,50,70,80,90,95,99,100]))
  print(np.histogram(z,[-10,-.25,-.15,-.05,0,.1,.2,.4,.8,1,2,5,100])[0])
