from data import *
import ctypes as ct,csv
from scipy.spatial import cKDTree
fn=ct.CDLL('./terrain10/kernel.so').run
fn.argtypes=[ct.c_int]+[np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')]*2+[ct.c_double]*5
g=np.load('terrain9/vote.npz')['grid']
l=np.load('terrain7/layers.npz');z=l['ground_z'];near=l['near'];roughness=l['roughness']
tr=np.loadtxt(src+'/trajectory_map.csv',delimiter=',',skiprows=1)
tq=tr[:,0]-1797472827.2046;at=np.argmin(abs(tq-516.8))
point=tr[at,1:4]+Rotation.from_quat(tr[at,4:]).apply([.1273,0,-.2511666667])
print('516.8',point,ss[np.argmin(np.linalg.norm(xy[:,:2]-point[:2],axis=1))])
cases={'base':(.85,.42,.16,.4),'delay60':(.85,.60,.16,.4),'reduce90':(.90,.42,.16,.4),'dec30':(.85,.42,.16,.3),'age00':(.85,.42,0,.4),'age35':(.85,.42,.35,.4)}
out=open('terrain10/limits.csv','w');wr=csv.writer(out);wr.writerow(['route','s','x','y','tail','curvature','roll','up','down','rough','instant',*cases])
for st,en in [(45,100),(100,145),(145,195),(195,228),(228,233),(233,242),(242,255),(255,279)]:
 p=np.load(f'terrain9/vref_{st}_{en}.npy')
 s0=np.r_[0,np.linalg.norm(np.diff(p,axis=0),axis=1).cumsum()]
 s=np.arange(0,s0[-1],.10)
 path=np.stack([np.interp(s,s0,u) for u in p.T],axis=1)
 delta=nd.gaussian_filter1d(np.gradient(path,axis=0),2.5,axis=0,mode='nearest')
 yaw=np.unwrap(np.arctan2(delta[:,1],delta[:,0]));kappa=abs(np.gradient(yaw,.1))
 inputs=[]
 for u,pt,theta,curv in zip(s,path,yaw,kappa):
  f=np.array([np.cos(theta),np.sin(theta)]);side=np.array([-f[1],f[0]])
  centers=pt+np.array([-.12,0,.325])[:,None]*f
  ix,jy=np.floor((pt-[x,y])/r).astype(int)
  rows,cols=np.mgrid[jy-6:jy+7,ix-6:ix+7]
  pts=np.stack([x+(cols+.5)*r,y+(rows+.5)*r],axis=-1)
  mask=(np.linalg.norm(np.maximum(abs(pts[:,:,None,:]-centers)-r/2,0),axis=-1)<=.3).any(2)
  costs=np.sort(g[rows,cols][mask].astype(float))
  assert costs.min()>=0 and costs.max()<=98
  tail=costs[-((len(costs)+4)//5):].mean()/98
  norm=[]
  for c in centers:
   mm=(np.linalg.norm(pts-c,axis=2)<.50)&near[rows,cols]&(g[rows,cols]<99)&(g[rows,cols]>=0)
   assert mm.sum()>=5
   grad=np.linalg.lstsq(np.c_[pts[mm]-c,np.ones(mm.sum())],z[rows,cols][mm],rcond=None)[0][:2]
   norm.append(np.arcsin(np.array([grad@side,grad@f])/np.hypot(1,np.linalg.norm(grad))))
  roll,pitch=np.array(norm).T
  inputs.append([u,tail,curv,max(abs(roll)),max(0,pitch.max()),min(0,pitch.min()),roughness[jy,ix]])
 arr=np.array(inputs)
 speeds=[]
 for key,params in cases.items():
  v=[]
  for i in range(len(arr)-1):
   inp=arr[i:i+101];output=np.empty((len(inp),2))
   err=fn(len(inp),inp,output,*params,.8)
   if err:raise ValueError(st,i,err,inp[err-1])
   v.append(output[0])
  if key=='base':instant=np.array(v)[:,0]
  speeds.append(np.array(v)[:,1])
 for i,vs in enumerate(zip(*speeds)):wr.writerow([st,s[i],*path[i],*arr[i,1:],instant[i],*vs])
 print(st,'dist516',round(np.linalg.norm(path-point[:2],axis=1).min(),2),'pitch min',round(np.degrees(arr[:,5].min()),1),'p10/median/max',np.percentile(speeds[0],[10,50,100]).round(3),'means',np.mean(speeds,axis=1).round(3),'maxdrop',np.max(np.array(speeds[0])-speeds,axis=1).round(3))
out.close()
