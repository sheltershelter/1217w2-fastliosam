from data import *
from pathlib import Path
root=Path('terrain2')
p=np.load(root/'planes.npz');ev=np.load(root/'evidence.npz')
up,down,up2,down2=[p[k] for k in ['up','down','up2','down2']]
train,test=ev['votes'].astype(int);seen,stable,bump,pit,gap,extreme=train
raw=np.load('raw/processed_map.npz')['grid'];seed=raw>=99
expand=lambda g:nd.binary_dilation(g,nd.generate_binary_structure(2,1),iterations=2)
assert np.array_equal(expand(seed),a>=99)
valid=np.isfinite(up)&(p['count']>=5)
duration=ev["span"]
persistent=((bump>=2)&(duration[0,1]>=1.5))|((pit>=2)&(duration[0,2]>=1.5))|((gap>=4)&(duration[0,3]>=1.5))|(extreme>.3*seen)
safe=valid&(up<.21)&(down<.19)&(up2<.145)&(down2<.12)&~persistent
consistent=(stable>=8)&(stable>=.72*seen)&(ev['span'][0,0]>=1.5)
old=np.load('weighted/verified.npz')['grid']
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
def stats(name,b):
 hard=b[j,i]>=99
 run=np.diff(np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2),axis=1)
 changed=(a>=99)&(b<99)
 tests=[(test[2]>=2)&(duration[1,1]>=1.5),(test[3]>=2)&(duration[1,2]>=1.5),(test[4]>=4)&(duration[1,3]>=1.5),np.load('hold.npz')['hits']>=4,(mid>=8)&(ground>=3)]
 print(name,round(hard.mean()*100,2),round(hard[west].mean()*100,2),round(run.max()*.02,2),changed.sum(),[(int((changed&k).sum()),int(((a>=99)&k).sum())) for k in tests],(changed&(test[1]>=4)).sum())
stats('B',a);stats('V1',old)
for name,weak in [('signed',safe&consistent),('strict',safe&consistent&(bump==0)&(pit==0)&(up<.15)&(down<.15))]:
 weak &= seed&~((mid>=8)&(ground>=3))
 keep=expand(seed&~weak)
 soften=(a>=99)&~keep&(raw>=0)&~persistent&~((mid>=8)&(ground>=3))
 cost=np.zeros_like(a,dtype=int)
 cost[weak]=np.rint(76+22*np.maximum.reduce([up[weak]/.21,down[weak]/.19,1-stable[weak]/seen[weak]])).clip(76,98)
 for _ in range(2):cost=np.maximum(cost,nd.maximum_filter(cost,footprint=nd.generate_binary_structure(2,1))-33)
 b=a.copy();b[soften]=np.maximum(np.where(seed[soften],0,raw[soften]),np.maximum(62,cost[soften]))
 assert np.array_equal(b<0,a<0) and np.all(b[keep]>=99)
 stats(name,b)
 np.savez_compressed(root/(name+'.npz'),grid=b,xy=m['xy'],res=m['res'],frame=m['frame'],weak=weak)
print('west seed',[(int(z[j,i][west].sum())) for z in [seed,seed&valid,seed&safe,seed&consistent,seed&persistent,seed&(down>=.19),seed&(up>=.21)]])
# Hard veto from the other fold. Report pre-veto losses separately.
def veto(v,d):
 return ((v[2]>=2)&(d[1]>=1.5))|((v[3]>=2)&(d[2]>=1.5))|((v[4]>=4)&(d[3]>=1.5))
def output(name,mask):
 kept=expand(seed&~mask)
 v=candidate.copy();v[kept]=a[kept]
 v[(a>=99)&guard]=100
 assert np.all(v[kept]==100) and np.array_equal(v<0,a<0)
 np.savez_compressed(root/(name+'.npz'),grid=v,xy=m['xy'],res=m['res'],frame=m['frame'],weak=mask)
 stats(name,v)
 return v
candidate=np.load(root/'signed.npz')['grid']
baseweak=np.load(root/'signed.npz')['weak']
guard=veto(test,duration[1])|(np.load('hold.npz')['hits']>=4)
proposal=output('proposal',baseweak&~guard)
if (root/'check.npz').exists():
 c=np.load(root/'check.npz');vv=c['votes'].astype(int);dd=c['span']
 for fold in range(2):
  vs=vv[fold];ds=dd[fold]
  for key,event in [('up',(vs[2]>=2)&(ds[1]>=1.5)),('down',(vs[3]>=2)&(ds[2]>=1.5)),('range',(vs[4]>=4)&(ds[3]>=1.5))]:
   print('audit',fold,key,'hits/total',((proposal<99)&(a>=99)&event).sum(),((a>=99)&event).sum())
  guard |= veto(vs,ds)
 final=output('final',baseweak&~guard)
 print('changed',(final!=a).sum(),'min',final[final!=a].min(),'max',final[final!=a].max())
