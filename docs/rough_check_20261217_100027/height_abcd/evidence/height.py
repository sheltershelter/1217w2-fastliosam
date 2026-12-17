import numpy as np,os,sys,json
from pathlib import Path
from scipy.spatial.transform import Rotation as Rot
w=Path(os.environ['W']); o=Path(os.environ['R']); a=o.parent/'offline'
bag=np.load(w/'a.npz'); t=float(bag['t']);g=bag['g'];i=bag['i']
def key(f):return np.loadtxt(f/'keyframe_pose.txt')
def tr(f):return np.loadtxt(f/'trajectory_map.csv',delimiter=',',skiprows=1)
def loc(name):return a if name=='ref' else (o/'B' if name=='B' else w/name/'RESULTS/KEY_FRAMES')
def err(T,P,dt=0):
 h=np.interp(T+dt,g[:,0],g[:,4])
 return P[:,2]-P[0,2]-(h-h[0])
def stats(e):return [np.sqrt(np.mean(e*e)),np.percentile(abs(e),95),max(abs(e))]
def solve(P,d):return np.linalg.lstsq(np.c_[P[:,:2],np.ones(len(P))],d,rcond=None)[0]
def design(P):return np.c_[P[:,:2],np.ones(len(P))]
def angle(b):return np.rad2deg(np.arctan(np.linalg.norm(b[:2])))
def rotation(b):
 n=np.r_[-b[:2],1];n/=np.linalg.norm(n);v=np.cross(n,[0,0,1]);return Rot.from_rotvec(v*np.arctan2(np.linalg.norm(v),n[2])/np.linalg.norm(v))
def report(T,P):
 d=err(T,P);b=solve(P,d);e=d-design(P)@b
 return np.r_[b,angle(b),stats(d),d[-1],stats(e)]
def buildB():
 f=loc('B');f.mkdir(exist_ok=True)
 k=key(a);T=k[:,0];P=k[:,1:4].copy();d=err(T,P);m=int(len(k)*.75)
 b=solve(P[:m],d[:m]);pivot=P[0];r=rotation(b);shift=pivot-r.apply(pivot)
 def move(v):return r.apply(v)+shift
 M=np.eye(4);M[:3,:3]=r.as_matrix();M[:3,3]=shift
 np.savetxt(f/'T_B_from_A.txt',M,fmt='%.13f')
 k[:,1:4]=move(P);k[:,4:7]=(r*Rot.from_euler('xyz',k[:,4:7])).as_euler('xyz')
 np.savetxt(f/'keyframe_pose.txt',k,fmt='%.9f')
 x=tr(a);x[:,1:4]=move(x[:,1:4]);x[:,4:8]=(r*Rot.from_quat(x[:,4:8])).as_quat()
 np.savetxt(f/'trajectory_map.csv',x,delimiter=',',header='stamp,x,y,z,qx,qy,qz,qw',comments='',fmt='%.9f')
 with open(a/'global.pcd','rb') as fi,open(f/'global.pcd','wb') as fo:
  while True:
   line=fi.readline();assert line;fo.write(line)
   if line.startswith(b'DATA'):assert line.strip()==b'DATA binary';break
  z=np.fromfile(fi,'<f4').reshape(-1,4);p=z[:,:3].copy();z[:,:3]=move(p);z.tofile(fo)
 with open(f/'global.pcd','rb') as fi:
  while not fi.readline().startswith(b'DATA'):pass
  read=np.fromfile(fi,'<f4').reshape(-1,4)
 assert np.array_equal(read,z)
 inv=np.max(np.linalg.norm(r.inv().apply(read[:,:3]-shift)-p,axis=1))
 print('B train',m,T[m-1]-t,T[m]-t,b,angle(b),'inverse',inv,len(p))
 print('A',report(T,P),'B',report(T,k[:,1:4]))
 print('heldout',stats(d[m:]),stats(err(T,k[:,1:4])[m:]))
 for j in np.array_split(np.arange(len(k)),5):
  train=np.delete(np.arange(len(k)),j);s=solve(P[train],d[train]);print('fold',j[0],angle(s),stats(err(T,rotation(s).apply(P))[j]))
if __name__=='__main__':buildB()
