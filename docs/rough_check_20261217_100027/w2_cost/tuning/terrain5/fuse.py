from pathlib import Path
import numpy as np
root=Path('terrain5')
files=sorted(root.glob('scans*.npy'))
assert {p.stem for p in files}=={f"scans{k}" for k in range(2,11)}
g=np.load('terrain4/planes.npz')['plane'][:,:,2].ravel()
cells=np.flatnonzero(np.isfinite(g));lookup=np.zeros(g.size,'i4');lookup[cells]=np.arange(len(cells))
N=len(cells);H=np.zeros((2,N,161),'f4')
def rows():
 for file in files:
  ids,d,zmin,z,zmax,n,t=np.load(file,mmap_mode='r')
  q=ids.astype(int);yield lookup[q],d,zmin,z,zmax,n,t,g[q]
for k,d,mn,z,mx,n,t,b in rows():
 sel=(t%5!=2)
 bins=np.clip(np.rint((z-b)*100)+80,0,160).astype('i4')
 for h,w in zip(H,[sel&(d<9),sel/(1+(d/9)**4)]): np.add.at(h,(k,bins),w)
res={'cells':cells}
for h,label in zip(H,'BC'):
 cum=h.cumsum(1)
 for pct in [10,50,90]:
  res[label+str(pct)]=np.where(cum[:,-1]>0,(np.argmax(cum>=cum[:,[-1]]*pct/100,axis=1)-80)/100+g[cells],np.nan)
del H,cum
counts={};first=np.full(N,np.inf);last=-first.copy()
for k,d,mn,z,mx,n,t,b in rows():
 near=d<9;tr=t%5!=2;train=near&tr;test=near&~tr
 center=res['B50'][k]
 calm=(n>=3)&(np.abs(z-center)<.065)&(mx-mn<.11)
 far=tr&~near
 for name,mask in [('near',train),('far',far),('calm',train&calm),('low',train&(mn<center-.15)),('high',train&(mx>center+.15)),('farLow',far&(mn<center-.15)),('val',test),('valLow',test&(mn<center-.15)),('valHigh',test&(mx>center+.15)),('valGround',test&(n>=3)&(mx-mn<.11))]:
  counts.setdefault(name,np.zeros(N,int))[:] += np.bincount(k[mask],minlength=N)
 for variant in 'BC':
  dz=np.abs(z-res[variant+'50'][k]);sel=test&(n>=3)&(mx-mn<.11)
  counts.setdefault(variant+'err',np.zeros(N,float))[:] += np.bincount(k[sel],weights=dz[sel],minlength=N)
 sel=train&calm
 np.minimum.at(first,k[sel],t[sel]);np.maximum.at(last,k[sel],t[sel])
np.savez_compressed(root/'levels.npz',**res,**counts,span=(last-first)/10)
