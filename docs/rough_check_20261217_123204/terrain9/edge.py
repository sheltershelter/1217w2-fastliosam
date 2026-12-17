from data import *
from pathlib import Path
l=np.load('terrain7/layers.npz')
src=l['pos_obs']|l['neg_obs']
z=l['ground_z']
# Require same-level support on multiple sides, never drop a directly voted source.
z0=np.where(l['near']&~src,z,np.nan)
adj=np.stack([np.roll(z0,(a,b),(0,1)) for a in [-1,0,1] for b in [-1,0,1] if a or b])
good=np.isfinite(adj)
supported=(good.sum(0)>=5)&(np.where(good,abs(adj-z0),0).max(0)<.055)
touch=nd.binary_dilation(src)
orig=l['hard']
removed=orig&~src&touch&supported&(l['roughness']<=.04)
hard=orig&~removed
assert np.all(hard[src])
# Retain original slope cost for contested cells, capped at soft maximum.
cost=l['soft'].copy()
cost[removed]=90
g=cost.astype('i1');g[nd.binary_dilation(hard)]=100
old=np.load('terrain8/ref.npz')['grid']
print('removed source, released, old unknown now free',removed.sum(),((old==100)&(g!=100)).sum(),((old<0)&(g>=0)).sum())
for idx in [0,2250]:
 print('s',ss[idx],g[j[idx],i[idx]],nd.distance_transform_edt((g>=0)&(g<99))[j[idx],i[idx]]*r)
for name in ['audit_pos','audit_neg','raw_pos','raw_neg']:
 print(name,'lost inflated',np.count_nonzero(l[name]&(old==100)&(g!=100)))
np.savez_compressed('terrain9/edge.npz',grid=g,hard=hard,xy=m['xy'],res=r,frame=m['frame'])
