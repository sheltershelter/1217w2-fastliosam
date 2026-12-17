from data import *
ids,first,num=np.unique(idx,return_index=True,return_counts=True)
z=Z[np.lexsort((Z,idx))]
f=num.cumsum()-num
med=np.full(a.size,np.nan);med[ids]=z[f+num//2]
raw=np.load('raw/processed_map.npz')['grid']
roi=(raw>=99)
# Fit ring around each occupied or affected cell without center returns
cells=np.flatnonzero((a>=0)&np.isfinite(med.reshape(a.shape)))
dy,dx=np.mgrid[-8:9,-8:9];ok=(dx**2+dy**2>=5)&(dx**2+dy**2<=64)
dx,dy=dx[ok],dy[ok];D=np.c_[dx*r,dy*r,np.ones(len(dx))]
prev=np.load('terrain3/planes.npz')
P=prev['plane'].reshape(-1,3).copy();err=prev['rmse'].ravel().copy()
H=np.zeros((a.size,4),'f4')
cells=np.flatnonzero((a>=99)&(np.load('terrain3/main.npz')['n']>=8)&np.isfinite(med.reshape(a.shape)))
# Cross-validate continuous broken planes on a spatial subset excluded from fitting.
val=(dx+2*dy)%5==0
for c in np.array_split(cells,32):
 u=c[:,None]+dx+w*dy
 b=med[np.clip(u,0,a.size-1)]
 valid=np.isfinite(b)&(u>=0)&(u<a.size)&(np.abs(c[:,None]%w-u%w)<=8)
 b=np.where(valid,b,np.nan)
 init=b-np.nanmedian(b,axis=1)[:,None]
 for ang in [-1,0,np.pi/4,np.pi/2,3*np.pi/4]:
  for cut in ([0] if ang==-1 else [-.5,0,.5]):
   axis=np.array([np.cos(ang),np.sin(ang)])
   d=D[:,:2]@axis-cut
   A=np.c_[D,np.maximum(d,0)] if ang!=-1 else D
   n=A.shape[1];residual=init
   for tol in [.42,.17,.095,.075]:
    wt=valid&~val&(abs(residual)<tol)
    normal=(wt@(A[:,:,None]*A[:,None,:]).reshape(len(A),-1)).reshape(-1,n,n)
    fit=np.linalg.solve(normal+1e-8*np.eye(n),(np.where(wt,b,0)@A)[...,None])[...,0]
    residual=b-fit@A.T
   score=np.sqrt(np.sum(np.where(valid&val,np.minimum(residual**2,.12**2),0),1)/np.maximum((valid&val).sum(1),1))
   if ang==-1:
    best=score.copy();base=score.copy();continue
   rmse=np.sqrt(np.sum(np.where(wt,residual**2,0),1)/np.maximum(1,wt.sum(1)))
   good=(score<best)&(score<base*.84)&(score<.05)&(rmse<.04)&((valid&val).sum(1)>=16)&(wt.sum(1)>=65)
   for side in [d<0,d>=0]:
    slope=fit[:,:2]+(fit[:,3,None]*axis if side is not None and np.all(d[side]>=0) else 0)
    good &= (wt[:,side].sum(1)>=18)&(np.linalg.norm(slope,axis=1)<=np.tan(np.deg2rad(12)))
   for vx,vy in [(1,1),(-1,1),(1,-1),(-1,-1)]:
    good &= wt[:,(dx*vx>=0)&(dy*vy>=0)].sum(1)>=7
   best[good]=score[good];sel=c[good];P[sel]=fit[good,:3];err[sel]=rmse[good]
   H[sel,:2]=axis;H[sel,2]=cut;H[sel,3]=fit[good,3]
xx=X-(x+(idx%w+.5)*r);yy=Y-(y+(idx//w+.5)*r)
res=Z-P[idx,2]-P[idx,0]*xx-P[idx,1]*yy-H[idx,3]*np.maximum(0,H[idx,0]*xx+H[idx,1]*yy-H[idx,2])
P[:,2]+=H[:,3]*np.maximum(0,-H[:,2])
P[:,:2]+=H[:,:2]*(H[:,3]*(H[:,2]<0))[:,None]
print('fitted',len(cells),'selected',np.count_nonzero(H[:,3]))
def layer(v):
 g=np.full(a.size,np.nan);g[ids]=v;return g.reshape(a.shape)
v=res[np.lexsort((res,idx))]
np.savez_compressed('terrain4/planes.npz',hinge=H.reshape(h,w,4),rough=layer(v[f+((num-1)*.85).astype(int)]-v[f+np.ceil((num-1)*.15).astype(int)]),plane=P.reshape(h,w,3),rmse=err.reshape(a.shape),up=layer(v[f+num-1]),down=layer(-v[f]),up2=layer(v[f+np.maximum(0,num-2)]),down2=layer(-v[f+(num>1)]),count=layer(num))
print('valid',np.isfinite(P[:,2]).sum())
