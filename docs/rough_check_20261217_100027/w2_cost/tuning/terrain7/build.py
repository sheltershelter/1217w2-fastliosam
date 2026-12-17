from data import *
from pathlib import Path
root=Path('terrain7')
files=sorted(Path('terrain6').glob('near*.npy'))
assert len(files)==9
ar=np.concatenate([np.load(f,mmap_mode='r') for f in files],axis=1)
ids,d,mn,med,mx,hi,n,vx,vy,t0=ar
cells,k=np.unique(ids.astype(int),return_inverse=True);N=len(cells)
def cnt(mask):return np.bincount(k[mask],minlength=N)
def layer(v,fill=0):
 out=np.full(a.size,fill,dtype=v.dtype);out[cells]=v;return out.reshape(a.shape)
def sub(v):return v.ravel()[cells]
# Use one sorted observation index for the initial surface and all three quantiles.
order=np.lexsort((med,k))
weight=1/(1+(d/7)**4)
def quantiles(mask,qs):
 ix=order[mask[order]]
 keys=k[ix]
 f=np.flatnonzero(np.r_[True,keys[1:]!=keys[:-1]])
 u=keys[f]
 cum=np.cumsum(weight[ix],dtype=float)
 start=cum[f]-weight[ix[f]]
 span=cum[np.r_[f[1:]-1,len(ix)-1]]-start
 result=[]
 for q in qs:
  out=np.full(N,np.nan)
  out[u]=med[ix[np.searchsorted(cum,start+q*span)]]
  result.append(out)
 return result
train=t0%5!=2
rear=(vx>=-3.5)&(vx<=-.4)&(abs(vy)<1.4)
initial,=quantiles(train&~rear,[.5])
clean=(abs(med-initial[k])<.07)&(mx-mn<.09)&(n>=3)
outside=(vx>0)|(d>3.5)
event=rear&(mx-initial[k]>=.15)
start=np.full(N,np.inf);end=-start.copy()
np.minimum.at(start,k[event&train],t0[event&train]);np.maximum.at(end,k[event&train],t0[event&train])
supported=(cnt(train&outside&clean)>=3)&((end-start)<=25)&(cnt(train&outside&(hi-initial[k]>.16)&(n>=2))<3)
exclude=event&supported[k]
use=train&~exclude
p10,z,q90=quantiles(use,[.10,.50,.90]);near=cnt(use)>=3
del order,weight
print('frames',len(np.unique(t0[train])),len(np.unique(t0[~train])),'removed',sum((train&exclude).astype(int)),'cells',sum(cnt(train&exclude)>0))
# Full PCD serves only as weak fallback.
ordr=np.lexsort((Z,idx));u,f,num=np.unique(idx,return_index=True,return_counts=True)
f=num.cumsum()-num
assert np.all(idx[ordr[f]]==u)
def pct(q):
 g=np.full(a.size,np.nan);g[u]=Z[ordr[f+np.floor((num-1)*q).astype(int)]];return g.reshape(a.shape)
p25,p90=pct(.25),pct(.90)
assert np.all(p90[np.isfinite(p25)]>=p25[np.isfinite(p25)])
base=layer(np.where(near,z,np.nan),np.nan)
def neighbors(v):
 return np.array([sub(np.roll(v,(dy,dx),(0,1))) for dx in [-1,0,1] for dy in [-1,0,1] if dx or dy])
adj=neighbors(base)
import warnings
with warnings.catch_warnings():
 warnings.simplefilter('ignore',RuntimeWarning)
 ref=np.nanmedian(adj,axis=0)
 wt=(abs(adj-z)<.085)
 sm=np.nanmedian(np.vstack((np.where(wt,adj,np.nan),z,z,z)),axis=0)
sm=np.where(near,sm,np.nan)
surface=layer(sm,np.nan)
def grad(axis):
 plus=sub(np.roll(surface,-1,axis));minus=sub(np.roll(surface,1,axis))
 return np.where(np.isfinite(plus+minus),(plus-minus)/(2*r),np.where(np.isfinite(plus),(plus-sm)/r,(sm-minus)/r))
# Robust central slope on three parallel transects across a 3x3 window.
def robust(axis):
 slopes=(np.roll(surface,-1,axis)-np.roll(surface,1,axis))/(2*r)
 a3=np.stack([sub(np.roll(slopes,z0,1-axis)) for z0 in [-1,0,1]])
 return np.where(np.isfinite(a3).sum(0)==3,np.median(a3,axis=0),grad(axis))
gx=robust(1);gy=robust(0)
slope=np.degrees(np.arctan(np.hypot(gx,gy)))
margin=.1*np.nan_to_num(np.hypot(gx,gy))
rough=np.maximum(0,.5*(q90-p10)-margin)
# Neighbor support flags top-only and bottom-only cells.
ref=np.where(np.isfinite(adj).sum(0)>=4,ref,sm)
floor=np.minimum(ref,sm)
top=np.maximum(ref,sm)
from rules import votes
def evidence(mask,excluded):
 return votes(k,mask,excluded,n,hi,mn,floor,top,N)
pos,neg=evidence(train,exclude)
testpos,testneg=evidence(~train,exclude)
testn=cnt(~train&~exclude)
rawpos,rawneg=evidence(~train,np.zeros_like(exclude))
valid=near&np.isfinite(slope)
pgrid=layer(pos&near);ngrid=layer(neg&near)
far=~layer(near)&(p90-p25>=.16)
labels,_=nd.label(far,np.ones((3,3)))
far &= np.bincount(labels.ravel())[labels]>=3
# Preserve tall continuous vertical structures even where near rays hit only the face.
bins=np.unique(idx.astype(np.int64)*10000+np.floor((Z-lo[idx])/.15).astype(int))
support=np.bincount(bins//10000,minlength=a.size).reshape(a.shape)
vertical=(support>=7)&(p90-p25>.65)
vertlabels,_=nd.label(vertical,np.ones((3,3)))
vertical &= np.bincount(vertlabels.ravel())[vertlabels]>=3
pgrid|=far|vertical
hard=pgrid|ngrid|layer(slope>16)
soft=np.maximum(np.interp(slope,[0,12,16],[0,55,90]),np.interp(rough,[.02,.09],[0,85]))
cost=layer(np.nan_to_num(soft).round().astype('i2'))
cost[hard]=0
for _ in range(2):cost=np.maximum(cost,nd.maximum_filter(cost,footprint=nd.generate_binary_structure(2,1))-24)
known=layer(valid)
cost[~known]=-1
distance=nd.distance_transform_edt(~hard)*r
np.savez_compressed(root/'layers.npz',raw_pos=layer(rawpos&valid),raw_neg=layer(rawneg&valid),positive=layer(pos&near),floor=layer(floor,np.nan),top=layer(top,np.nan),audit_pos=layer(testpos&valid),audit_neg=layer(testneg&valid),vertical=vertical,ground_z=np.where(layer(near),surface,p25),near=layer(near),slope=layer(slope,np.nan),roughness=layer(rough,np.nan),pos_obs=pgrid,neg_obs=ngrid,hard=hard,soft=cost,inflation=distance<=.20001,xy=m['xy'],res=r)
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
for name,rad,clear in [('base',.4,.65),('one',.2,.65),('trial',.2,.5)]:
 g=cost.astype('i1');g[distance<rad+1e-6]=100
 dist=nd.distance_transform_edt((g>=0)&(g<99))*r
 vals=g[j,i]
 print(name,'hard unknown clear',*[round(np.mean(z)*100,3) for z in [vals>=99,vals<0,dist[j,i]>=clear]],'west/downhill/uphill',*[round(np.mean(vals[z]>=99)*100,3) for z in [west,(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=45)&(xy[:,1]<49.2),(abs(xy[:,0]-35)<2)&(xy[:,1]>=10)&(xy[:,1]<35)]])
 np.savez_compressed(root/(name+'.npz'),grid=g,xy=m['xy'],res=r,frame=m['frame'])
print('holdout valid and disagreements',((testn>=3)&valid).sum(),((testpos|testneg)&valid&~sub(hard)).sum(),((testpos|testneg)&valid).sum())
print('path samples')
for s0 in [0,45,100,145,195,228,233,242,255,275,279]:
 l=int(s0*50); print(s0,xy[l,:2],vals[l],round(dist[j[l],i[l]],2))

print('unfiltered holdout',sum((cnt(~train)>=3)&valid),sum((rawpos|rawneg)&valid&~sub(hard)),sum((rawpos|rawneg)&valid))
