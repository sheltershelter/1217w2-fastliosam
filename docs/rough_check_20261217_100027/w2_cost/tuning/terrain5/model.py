from data import *
from pathlib import Path
root=Path('terrain5')
A=np.load('terrain4/verified.npz')['grid']
raw=np.load('raw/processed_map.npz')['grid']
seed=(raw>=99)&~(np.load('terrain2/final.npz')['weak']|np.load('terrain3/final.npz')['release']|np.load('terrain4/piece.npz')['soft'])
def expand(q):return nd.binary_dilation(q,nd.generate_binary_structure(2,1),iterations=2)
assert np.array_equal(expand(seed),np.load('terrain4/piece.npz')['keep'])
block=(np.load('hold.npz')['hits']>=4)|((mid>=8)&(ground>=3))
for step in [3,4]:
 for part in ['main','audit']:
  e=np.load('terrain%d/%s.npz'%(step,part))
  block|=(e['pit']>0)|(e['static']>0)
obs=np.load(root/'levels.npz');cells=obs['cells']
def layer(z,empty=False):
 out=np.full(a.size,empty,dtype=z.dtype);out[cells]=z;return out.reshape(a.shape)
def sub(q):return q.ravel()[cells]
p=np.load('terrain4/planes.npz')
plane=p['plane'][:,:,2].ravel()[cells]
up,down,up2,down2=[sub(p[k]) for k in ('up','down','up2','down2')]
lowcase=(down>=.15)&(up<.18)&(up2<.125)&(sub(p['count'])>=5)
base=lowcase&~sub(block)&(obs['near']>=8)
B=obs['B50'];C=obs['C50'];bs=obs['B90']-obs['B10'];cs=obs['C90']-obs['C10']
# slope-independent neighbor test uses the median of adjacent estimated heights
def smooth(z):
 q=layer(z,np.nan)
 adj=np.stack([np.roll(q,(dy,dx),(0,1)).ravel()[cells] for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy])
 return (np.sum(abs(adj-z)<.09,axis=0)>=6)
nb=smooth(B);nc=smooth(C)
br=(bs<.105)&nb
cr=(cs<.105)&nc
dr=br&(obs['calm']>=8)&(obs['span']>=2)&(obs['low']==0)&(obs['farLow']>=2)&(obs['calm']>=obs['near']*.55)
tol=.2*np.sum(np.abs(p["plane"][:,:,:2].reshape(-1,2)[cells]),axis=1)
er=nb&nc&(bs<.105+tol)&(cs<.105+tol)&(obs["calm"]>=8)&(obs["span"]>=2)&(obs["low"]==0)&(obs["farLow"]>=2)&(obs["calm"]>=obs["near"]*.55)&(abs(C-plane)<.06)&(abs(C-B)<.035)&(sub(p["rmse"])<=.04)
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
steep=(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=45)&(xy[:,1]<49.2)
gradual=(abs(xy[:,0]-35)<2)&(xy[:,1]>=10)&(xy[:,1]<35)
bottom=(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=42)&(xy[:,1]<45)
des=np.genfromtxt('terrain4/descent.csv',delimiter=',',skip_header=1)
ids=((des[:,1]-y)/r).astype(int)*w+((des[:,0]-x)/r).astype(int)
targets=np.isin(cells,ids[des[:,2]>=.25])
print('target21 near>=8/low0/farLow>=2/noVeto/noHigh',*[sum(targets&k) for k in [obs['near']>=8,obs['low']==0,obs['farLow']>=2,~sub(block),lowcase]])
print('variant,all,west,descent,bottom,ascent,longest_m,reclassified_sources,changed_cells,21_supported,21_reclassified,validation_low_sources,validation_sparse_sources')
for tag,decision,ground,spr in [('A',np.zeros_like(base),plane,bs),('B',br,B,bs),('C',cr,C,cs),('D',dr,B,bs),('E',er,C,cs),('E_review',er&(obs['valLow']==0)&(obs['val']>=3)&(obs['valGround']>=3),C,cs)]:
 release=seed&layer(base&decision)
 keep=expand(seed&~release)
 change=(A>=99)&expand(release)&~keep&(raw>=0)&~block
 g=A.copy()
 price=np.where(release,layer(76+np.nan_to_num(spr*160).clip(0,22)),0).astype('i2')
 for _ in range(2):price=np.maximum(price,nd.maximum_filter(price,footprint=nd.generate_binary_structure(2,1))-20)
 g[change]=np.maximum.reduce([price[change],np.where(raw[change]>=99,76,raw[change]),np.full(change.sum(),58)])
 assert np.array_equal(A<0,g<0) and np.all(g[keep]>=99) and not (change&block).any()
 hard=g[j,i]>=99
 runs=np.diff(np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2),axis=1)
 print(tag,*[round(100*u.mean(),2) for u in [hard,hard[west],hard[steep],hard[bottom],hard[gradual]]],round(.02*runs.max(),2),release.sum(),change.sum(),sum(targets&decision),sum(targets&sub(release)),sum(sub(release)&(obs['valLow']>0)),sum(sub(release)&(obs['val']<3)),sep=',')
 np.savez_compressed(root/(tag+'.npz'),grid=g,xy=m['xy'],res=m['res'],frame=m['frame'],release=release,estimate=layer(ground,np.nan).astype('f4'),accepted=layer(decision&base),ground=layer(np.where(decision&base,ground,plane),np.nan).astype('f4'))
for tag in 'BC':
 sel=(obs['valGround']>=3)&(obs['near']>=8)&(obs['far']>0)&np.isfinite(B)
 print(tag,'height median/P95 per-cell MAE',sel.sum(),np.percentile(obs[tag+'err'][sel]/obs['valGround'][sel],[50,95]))
