from data import *
from pathlib import Path
p=np.load('scans.npz');hits=p['hits'];flat=p['flat']
raw=np.load('raw/processed_map.npz')['grid'];q=raw>=99
cross=nd.generate_binary_structure(2,1)
expand=lambda mask:nd.binary_dilation(mask,cross,iterations=2)
assert np.array_equal(expand(q),a>=99)
order=np.lexsort((Z,idx));ids,k,n=np.unique(idx[order],return_index=True,return_counts=True)
v=Z[order]
def layer(vals):
 u=np.full(a.size,np.nan);u[ids]=vals;return u.reshape(a.shape)
med=layer(v[k+n//2]);top=layer(v[k+n-1]);bottom=layer(v[k])
span=top-bottom
# Adjacent surfaces must be present and smooth
hi=nd.maximum_filter(np.nan_to_num(med,nan=-1000),3);ll=nd.minimum_filter(np.nan_to_num(med,nan=1000),3)
support=nd.convolve((~np.isnan(med)).astype(int),np.ones((3,3),int))
core=layer(v[k+np.maximum(n-2,0)]-v[k+np.minimum(n-1,1)])
rep=(hits>=4)&(a>=99)
for label,cap,fmin,hmax in [('guarded',.18,8,0),('balanced',.21,8,1),('trial',.24,6,2)]:
 weak=q&(span<=cap)&(flat>=fmin)&(hits<=hmax)&(flat>=8*hits)&(support>=8)&(hi-ll<=.10)&(core<.15)&(layer(n)>=8)&(top-med<.145)&(med-bottom<.145)
 # Keep every seed protecting a repeatedly observed height discontinuity
 weak &= ~expand(rep)
 danger=expand(q&~weak)
 removed=(a>=99)&~danger&(raw>=0)&~((mid>=8)&(ground>=3))
 out=a.copy();out[removed]=np.minimum(raw[removed],98)
 score=np.zeros_like(a,dtype=int)
 score[weak]=np.clip(np.rint(75+15*(span[weak]-.15)/(.24-.15)+8*hits[weak]/2),75,98)
 for _ in range(2):score=np.maximum(score,nd.maximum_filter(score,footprint=cross)-33)
 out[removed]=np.maximum(score[removed],np.where(q[removed],0,out[removed]))
 assert np.all(out[rep]>=99) and np.all(out[a<0]<0)
 print(label,weak.sum(),removed.sum(),(out[j,i]>=99).mean(),(removed&(raw<0)).sum())
 Path(label).mkdir(exist_ok=True)
 np.savez_compressed(label+'/processed_map.npz',grid=out,xy=m['xy'],res=m['res'],frame=m['frame'])
# Use h18 as a sensitivity mask only. Recover hard cells wherever strong evidence remains.
b=np.load('h18/processed_map.npz')['grid']
for label in ['fusion','strict']:
 stable=(flat>=6)&(hits<=1)&(flat>=10*hits)
 weak=q&(span<.18)&stable&(support>=7)&(hi-ll<=.12)&(layer(n)>=5)&(top-med<.15)&(med-bottom<.15)
 protected=expand(q&~weak)
 removed=(a>=99)&(b>=0)&(b<=98)&~protected&(raw>=0)&(hits<2)&(flat>=3)&~((mid>=8)&(ground>=3))
 if label=='strict':removed &= (hits==0)&(flat>=6)
 out=a.copy();out[removed]=np.maximum(b[removed],np.where(q[removed],95,62))
 print(label,weak.sum(),removed.sum(),(out[j,i]>=99).mean())
 Path(label).mkdir(exist_ok=True)
 np.savez_compressed(label+'/processed_map.npz',grid=out,xy=m['xy'],res=m['res'],frame=m['frame'])
# Conservative floor for softened cells, never overwrite unsupported space.
for label in ['weighted']:
 protect=expand(q&((hits>=2)|((mid>=8)&(ground>=3))|(flat<5)|(high>0)|(span>=.18)|(support<7)|(hi-ll>.12)))
 removed=(a>=99)&(b>=0)&(b<=98)&~protect&(raw>=0)&(hits<2)&(flat>=4)&(flat>=10*hits)&~((mid>=8)&(ground>=3))
 out=a.copy()
 out[removed]=np.maximum(b[removed],np.where(q[removed],95,62))
 Path(label).mkdir(exist_ok=True)
 np.savez_compressed(label+'/processed_map.npz',grid=out,xy=m['xy'],res=m['res'],frame=m['frame'])
