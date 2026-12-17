from data import *
from pathlib import Path
root=Path('terrain4')
v3=np.load('terrain3/verified.npz')['grid']
raw=np.load('raw/processed_map.npz')['grid']
prior=np.load('terrain2/final.npz')['weak']|np.load('terrain3/final.npz')['release']
seed=(raw>=99)&~prior
cross=nd.generate_binary_structure(2,1)
def expand(g):return nd.binary_dilation(g,cross,iterations=2)
assert np.all(v3[expand(seed)]>=99)
hold=np.load('hold.npz')['hits']>=4
dense=(mid>=8)&(ground>=3)
def load(k):
 with np.load(k+'.npz') as z:return dict(z)
def veto(e):return (e['pit']>0)|(e['static']>0)
orig=veto(load('terrain3/main'))|veto(load('terrain3/audit'))
def classify(folder):
 p=load(folder+'/planes');e=load(folder+'/main');d=load(folder+'/audit')
 blocked=orig|hold|dense|veto(e)|veto(d)
 rough=np.maximum(p['rmse'],p['rough']/2)
 valid=np.isfinite(rough)&(p['count']>=8)
 supported=(e['flat']>=8)&(e['span']>=2)&(e['flat']>=.75*e['n'])&(e['extreme']<=.25*e['n'])&(d['flat']>=4)&(d['flat']>=.65*d['n'])
 # Require continuous surface support around isolated high/low outliers.
 good=valid&(rough<=.065)&(p['up2']<.125)&(p['down2']<.105)&(p['up']<.18)&(p['down']<.15)
 around=nd.convolve(good.astype('u1'),np.ones((3,3),'u1'))
 terrain=good&supported&~blocked&(around>=6)
 risk=np.maximum.reduce([rough/.065,p['up2']/.125,p['down2']/.105])
 value=np.rint(np.nan_to_num(risk).clip(0,1)*22+76).astype('i2')
 return terrain,blocked,value,good,p
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
steep=(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=45)&(xy[:,1]<49.2)
gradual=(abs(xy[:,0]-35)<2)&(xy[:,1]>=10)&(xy[:,1]<35)
bottom=(abs(xy[:,0]-36)<1.5)&(xy[:,1]>=42)&(xy[:,1]<45)
def stats(name,g):
 hard=g[j,i]>=99
 runs=np.diff(np.flatnonzero(np.diff(np.r_[False,hard,False])).reshape(-1,2),axis=1)
 print(name,*[round(100*arr.mean(),2) for arr in [hard,hard[west],hard[steep],hard[bottom],hard[gradual]]],round(.02*runs.max(),2),((v3>=99)&(g<99)).sum(),(g>v3).sum())
print('variant all west descent bottom ascent longest released raised')
stats('V3',v3)
for label,folder in [('plane','terrain3'),('piece','terrain4')]:
 terrain,blocked,value,good,p=classify(folder)
 soft=seed&terrain
 keep=expand(seed&~soft)
 # Demotion confined to known cells; preserve other vetoes in the old inflation mask.
 eligible=(v3>=99)&~keep&~blocked&(raw>=0)&expand(soft)&good
 spread=soft|(prior&terrain&(raw>=99))
 score=np.where(spread,value,0)
 for _ in range(2):score=np.maximum(score,nd.maximum_filter(score,footprint=cross)-20)
 out=v3.copy()
 out[eligible]=np.maximum(score[eligible],np.where(raw[eligible]>=99,76,raw[eligible]))
 raise_mask=(v3>=0)&(v3<99)
 out[raise_mask]=np.maximum(v3[raise_mask],score[raise_mask])
 assert np.all(out[keep]>=99) and np.array_equal(out<0,v3<0)
 assert not ((out<99)&(v3>=99)&blocked).any()
 stats(label+'_split',out)
 print('soft spread',spread.sum(),'new terrain sources',soft.sum(),'protected sources',(seed&~soft).sum(),'protected footprint',keep.sum(),'new source soft',(soft&eligible).sum())
 np.savez_compressed(root/(label+'.npz'),grid=out,xy=m['xy'],res=m['res'],frame=m['frame'],soft=soft,keep=keep,spread=spread)
 if label=='piece':
  hinge=p['hinge'][:,:,3]!=0
  for z in [steep, bottom, gradual]:
   print('segment metres fit/seed/terrain/keep',*[round(.02*q[j,i][z].sum(),2) for q in [hinge,seed,soft,keep]])
