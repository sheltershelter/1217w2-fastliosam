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
P=np.full((a.size,3),np.nan);err=np.full(a.size,np.nan)
for c in np.array_split(cells,120):
 u=c[:,None]+dx+w*dy
 b=med[np.clip(u,0,a.size-1)]
 valid=np.isfinite(b)&(u>=0)&(u<a.size)&(np.abs(c[:,None]%w-u%w)<=8)
 b=np.where(valid,b,np.nan)
 residual=b-np.nanmedian(b,axis=1)[:,None]
 for tol in [.42,.22,.12,.075]:
  weight=valid&(abs(residual)<tol)
  normal=(weight@(D[:,:,None]*D[:,None,:]).reshape(len(D),9)).reshape(-1,3,3)
  fit=np.linalg.solve(normal+1e-9*np.eye(3),(np.where(weight,b,0)@D)[...,None])[...,0]
  residual=b-fit@D.T
 rmse=np.sqrt(np.sum(np.where(weight,residual**2,0),axis=1)/np.maximum(1,weight.sum(1)))
 good=(weight.sum(1)>=55)&(rmse<=.045)&(np.linalg.norm(fit[:,:2],axis=1)<=np.tan(np.deg2rad(12)))
 for vx,vy in [(1,1),(-1,1),(1,-1),(-1,-1)]:
  good &= weight[:,(dx*vx>=0)&(dy*vy>=0)].sum(1)>=9
 P[c[good]]=fit[good];err[c[good]]=rmse[good]
res=Z-P[idx,2]-P[idx,0]*(X-(x+(idx%w+.5)*r))-P[idx,1]*(Y-(y+(idx//w+.5)*r))
def layer(v):
 g=np.full(a.size,np.nan);g[ids]=v;return g.reshape(a.shape)
v=res[np.lexsort((res,idx))]
np.savez_compressed('terrain3/planes.npz',rough=layer(v[f+((num-1)*.85).astype(int)]-v[f+np.ceil((num-1)*.15).astype(int)]),plane=P.reshape(h,w,3),rmse=err.reshape(a.shape),up=layer(v[f+num-1]),down=layer(-v[f]),up2=layer(v[f+np.maximum(0,num-2)]),down2=layer(-v[f+(num>1)]),count=layer(num))
print('valid',np.isfinite(P[:,2]).sum())
