from data import *
from pathlib import Path
root=Path('terrain3')
def read(k):
 with np.load(root/(k+'.npz')) as obj:return dict(obj)
p=read('planes');ev=read('main');audit=read('audit')
b=np.load('terrain2/verified.npz')['grid'];weak=np.load('terrain2/final.npz')['weak']
raw=np.load('raw/processed_map.npz')['grid'];seed=(raw>=99)&~weak
slope=np.degrees(np.arctan(np.linalg.norm(p['plane'][:,:,:2],axis=2)))
rough=np.maximum(p['rmse'],p['rough']/2)
valid=np.isfinite(slope)&(p['count']>=8)
eligible=valid&(rough<=.05)&(p['up']<.18)&(p['down']<.15)&(p['down2']<.105)&(p['up2']<.125)&~((mid>=8)&(ground>=3))
cross=nd.generate_binary_structure(2,1)
def expand(g):return nd.binary_dilation(g,cross,iterations=2)
def support(e):return (e['flat']>=8)&(e['span']>=2)&(e['flat']>=.75*e['n'])&(e['extreme']<=.25*e['n'])
def veto(e,follow):
 return (e['pit']>0)|((e['static']>0) if follow else ((e['jump']+e['high'])>0))
v2hard=b>=99
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
steep=(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=45)&(xy[:,1]<49.2)
gradual=(abs(xy[:,0]-35)<2)&(xy[:,1]>=10)&(xy[:,1]<35)
def stats(label,v):
 hard=v[j,i]>=99
 runs=np.diff(np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2),axis=1)
 diff=v2hard&(v<99)
 print(label,*[round(100*arr.mean(),2) for arr in [hard,hard[west],hard[steep],hard[gradual]]],round(.02*runs.max(),2),diff.sum(),(diff&(audit['static']>0)).sum(),(diff&(audit['pit']>0)).sum(),(diff&(np.load('hold.npz')['hits']>=4)).sum())
def calc(follow,check):
 blocked=veto(ev,follow)
 if check:blocked |= veto(audit,follow)
 allowed=eligible&support(ev)&~blocked
 if check: allowed &= (audit['flat']>=4)&(audit['flat']>=.65*audit['n'])
 release=seed&allowed&(np.load('hold.npz')['hits']<4)
 keep=expand(seed&~release)
 change=v2hard&~keep&(raw>=0)&~blocked&expand(release)&~((mid>=8)&(ground>=3))
 change &= (np.load('hold.npz')['hits']<4)&eligible&support(ev)
 out=b.copy()
 # Terrain floor rises with slope and residual roughness.
 grade=np.interp(slope,[0,2,5,8,12],[0,10,25,45,70])
 penalty=np.select([rough<=.015,rough<=.03,rough<=.045],[0,12,26],40)
 cost=np.nan_to_num(np.rint(grade+penalty),nan=0).clip(0,98).astype(int)
 soft=valid&(b>=0)&(b<99)&support(ev)
 out[soft]=np.maximum(b[soft],cost[soft])
 out[change]=np.maximum.reduce([cost[change],np.where(seed[change],76,58),np.where(raw[change]>=99,0,raw[change])])
 assert np.array_equal(out<0,a<0) and np.all(out[keep]>=99)
 return out,change,release
print('variant all west downhill uphill max_run released audit_static audit_pit old_hits')
stats('B',a);stats('V2',b)
for label,follow,check in [('before_audit',True,False),('no_follow',False,True),('final',True,True)]:
 out,change,release=calc(follow,check)
 stats(label,out)
 print('eligible seeds',release.sum(),'actual seed',(change&seed).sum(),'raised',(out>b).sum())
 np.savez_compressed(root/(label+'.npz'),grid=out,xy=m['xy'],res=m['res'],frame=m['frame'],release=release)
print('rough bins',np.histogram(rough[j,i][valid[j,i]],bins=[0,.015,.03,.045,100])[0])
for z in [steep,west,gradual]:
 k=z&seed[j,i]
 print('seed along route m',[round(.02*g[j,i][k].sum(),2) for g in [seed,valid,eligible,support(ev),veto(ev,True),release]])
 print('slope/rough',np.nanpercentile(slope[j,i][z],[10,50,90]),np.nanpercentile(rough[j,i][z],[10,50,90]))
