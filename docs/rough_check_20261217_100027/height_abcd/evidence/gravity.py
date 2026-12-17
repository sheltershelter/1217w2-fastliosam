from height import *
from scipy.spatial.transform import Slerp
raw=np.load(w/'rawz.npy')
def window(x,left,right):return x[(x[:,0]-t>=left)&(x[:,0]-t<right)]
def inter(x,T):return np.stack([np.interp(T,x[:,0],v) for v in x[:,1:].T],axis=1)
def grav(x,mode='raw',step=10,start=5,end=645):
 # compare integrated specific force with velocity change. Mapping XY yaw from GNSS trajectory.
 q=raw if mode=='raw' else i
 q=window(q,start,end);T=q[:,0]-(0.045 if mode=='avg' else 0)
 a=q[:,6:9]*([1,-1,-1] if mode=='raw' else [1,1,1])
 R=Slerp(x[:,0],Rot.from_quat(x[:,4:]))(T).as_matrix()
 r=np.deg2rad(-100.8);c,s=np.cos(r),np.sin(r);V=raw[:,3:6]@np.array([[c,s,0],[-s,c,0],[0,0,-1]])
 blocks=[];rhs=[];ts=[]
 for h in np.arange(start,end-step+.01,step):
  l,u=np.searchsorted(T,t+np.array([h,h+step]));u=min(u,len(T)-1);m=slice(l,u+1)
  dt=T[u]-T[l]
  obs=np.trapz((R[m]@a[m,:,None])[:,:,0],T[m],axis=0)/dt
  dv=(V[np.searchsorted(raw[:,0],T[u])]-V[np.searchsorted(raw[:,0],T[l])])/dt
  blocks.append(np.c_[np.eye(3),np.trapz(R[m],T[m],axis=0)/dt]);rhs.append(obs-dv);ts.append(h)
 H=np.vstack(blocks);b=np.hstack(rhs)
 sol=np.linalg.lstsq(H,b,rcond=None)[0];s0=np.linalg.lstsq(H[:,:5],b,rcond=None)[0]
 out=np.r_[sol[:3],sol[3:],-sol[:2]/sol[2],np.std((b-H@sol).reshape(-1,3),axis=0)[:2],-s0[:2]/s0[2]]
 return out
def compare(x):
 k=key(a);m=inter(x,k[:,0])[:,:3]
 print('dense at ref times',report(k[:,0],m))
 for l,u in [(5,25),(130,150),(600,640)]:
  q=window(x,l,u);r=Rot.from_quat(q[:,4:8]).as_matrix().mean(0);imu=window(i,l,u);force=r@imu[:,6:9].mean(0)
  print('rest',l,'rpy',Rot.from_matrix(r).as_euler('xyz',degrees=True),'projected',force,'slope',-force[:2]/force[2])
if __name__=='__main__':
 np.set_printoptions(precision=5,suppress=True)
 x=tr(a);compare(x)
 for mode in ['raw','avg']:
  for step in [5,10,20,40]:print(mode,step,grav(x,mode,step))
  print('move',grav(x,mode,10,175,585))
 k=key(a);T=k[:,0];P=k[:,1:4]
 for shift in [-.1,0,.045,.1]:
  d=err(T,P,shift);b=solve(P,d);print('shift',shift,angle(b),stats(d-design(P)@b))
 h=np.interp(T,raw[:,0],raw[:,1]);d=P[:,2]-P[0,2]-h+h[0];b=solve(P,d);print('raw h',angle(b),stats(d-design(P)@b))
