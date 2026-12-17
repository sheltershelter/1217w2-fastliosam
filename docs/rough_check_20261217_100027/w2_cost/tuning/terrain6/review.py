"""Run from tuning. Reuse the original calculations without writing experiment files."""
from pathlib import Path
source=Path('terrain6/build.py').read_text().split('np.savez_compressed')[0]
assert 'np.save' not in source
exec(compile(source,'terrain6/build.py','exec'))
basegrid=np.load(root/'trial_verified.npz')['grid']
check=cost.copy();check[distance<=.20001]=100
assert np.array_equal(check,basegrid)
print('reproduced',check.size)
def report(name,H,C=cost):
 g=C.copy();g[nd.distance_transform_edt(~H)*r<=.20001]=100
 common=(g>=0)&(g<99)&(basegrid>=0)&(basegrid<99)
 print(name,'newHard lostHard softUp softDown routeHard%',(H&~hard).sum(),(hard&~H).sum(),((g>basegrid)&common).sum(),((g<basegrid)&common).sum(),round((g[j,i]>=99).mean()*100,4),'changedGrid',(g!=basegrid).sum())
def withpos(mask):
 return layer((mask&near)|(neg&near)|(slope>16))|vertical|far
def hit(msk,threshold):
 return cnt(msk&(n>=2)&(hi>=floor[k]+threshold)&((hi<=floor[k]+.8)|(mn>floor[k]+.16)))
n0=hit(use,.16)
p0=(n0>=3)&(n0>=.25*obs)
print('margin suppresses pos',sum(near&p0&~pos))
report('no_positive_margin',withpos(p0))
rough0=rough+margin
def soften(ro):
 c=layer(np.nan_to_num(np.maximum(np.interp(slope,[0,12,16],[0,55,90]),np.interp(ro,[.02,.09],[0,85]))).round().astype('i2'))
 for _ in range(2):c=np.maximum(c,nd.maximum_filter(c,footprint=nd.generate_binary_structure(2,1))-24)
 c[~known]=-1
 return c
# recompute unclipped roughness directly from weighted quantiles
c0=soften(.5*(fuse(use,.90)-fuse(use,.10)))
report('no_rough_margin',hard,c0)
report('neither_margin',withpos(p0),c0)
report('without_vertical',layer((pos&near)|(neg&near)|(slope>16))|far)
report('without_far',layer((pos&near)|(neg&near)|(slope>16))|vertical)
print('duplicate pos+neg',sum(pos&neg&near),'far/vertical overlap',(far&vertical).sum())
pAll,negAll,alln=evidence(train)
print('exclude heldout rows',int((~train&exclude).sum()),'cells',sum(cnt(~train&exclude)>0))
print('excluded potential lows',int((train&exclude&(mn<top[k]-.18)).sum()))
report('restore_negative_votes',hard|layer(negAll&near))
report('restore_all_votes_fixed_ground',withpos(pAll)|layer(negAll&near))
for label,mask in [('filtered',~train&~exclude),('unfiltered',~train)]:
 pp,nn,oo=evidence(mask)
 cells0=(pp|nn)&valid
 print(label,'heldout',sum((oo>=3)&valid),sum(cells0),sum(cells0&~sub(hard)),sum(nn&valid&~sub(hard)))
raw=cnt(use&(hi>=floor[k]+.16+margin[k])&(n>=2)&((hi<=floor[k]+.8)|(mn>floor[k]+.16)))
report('no_25pct_pos',withpos(raw>=3))
report('no_3frames_pos',withpos(raw>=.25*obs))
print('near weighted pass min n',obs[near].min(),'positive sample insufficient',sum((cnt(use&(n>=2))<3)&near))
print('same map two clearance',np.array_equal(basegrid,np.load(root/'one_verified.npz')['grid']))
walls=np.loadtxt(root/'walls.csv',delimiter=',',skiprows=1)
ix,iy=((walls[:,:2]-[x,y])/r).astype(int).T
w0=layer(pos&near)|far
print('walls pos without/with vertical',w0[iy,ix].sum(),pgrid[iy,ix].sum(),'unique positive',np.sum(vertical&~w0))
print('vertical overlap previously steep',np.sum(vertical&~w0&layer(slope>16)),'negative',np.sum(vertical&~w0&ngrid))
goodobs=cnt(use&(n>=2))
pvalid=(raw>=3)&(raw>=.25*goodobs)
report('pos_denominator_eligible_only',withpos(pvalid))
print('positive difference',sum(pvalid&~pos&near))
both=layer((raw>=3)&(raw<.25*obs)&near)&~hard
print('25pct excluded where test also sees positive',sum((both&layer(testpos&valid)).ravel()))
print('clearance mask differences')
dist_uninflated=nd.distance_transform_edt(known&~hard)*r
dist_trial=nd.distance_transform_edt((basegrid>=0)&(basegrid<99))*r
q=(dist_uninflated>=.65)!=(dist_trial>=.50)
print(q.sum(),q[j,i].sum())
