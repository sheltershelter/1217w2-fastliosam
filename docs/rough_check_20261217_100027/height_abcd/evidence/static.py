from gravity import *
from scipy.optimize import least_squares
def estimate(u,init=(5,25),end=(600,640)):
 a0,b0=[window(i,*j)[:,6:9].mean(0) for j in (init,end)]
 R0,R1=[Rot.from_quat(window(u,*j)[:,4:8]).as_matrix().mean(0) for j in (init,end)]
 def residual(s):
  up=np.r_[-s,1];up/=np.linalg.norm(up)
  return b0-a0-9.718*(R1-R0).T@up
 sol=least_squares(residual,[0,0]);up=np.r_[-sol.x,1];up/=np.linalg.norm(up)
 bias=a0-9.718*R0.T@up
 return sol.x,bias,np.linalg.norm(sol.fun),np.linalg.cond(sol.jac)
if __name__=='__main__':
 np.set_printoptions(precision=5,suppress=True)
 for n in ['ref','A','C','D1','D2','D3','Dcheck','B']:
  f=loc(n)
  if not (f/'global.pcd').exists():continue
  x=tr(f if n in ('ref','B') else w/n);k=key(f)
  for a0 in ([5,65,130] if n=='ref' else [5]):
   b,bias,res,cond=estimate(x,(a0,a0+20))
   print(n,a0,b,angle(b),bias,res,cond,'eval',stats(err(k[:,0],rotation(b).apply(k[:,1:4]))))
