from data import *
# compare ground with low percentile of pre-existing PCD; sufficient per-cell coverage only
order=np.lexsort((Z,idx));u,f,n=np.unique(idx[order],return_index=True,return_counts=True)
p25=Z[order[f+n//4]];p75=Z[order[f+3*n//4]]
for folder in ['.','aligned']:
 l=np.load(folder+'/terrain7/layers.npz')
 mask=(n>=5)&(p75-p25<.10)&(l['near'].ravel()[u])&(l['roughness'].ravel()[u]<.05)
 dz=np.abs(l['ground_z'].ravel()[u]-p25)
 print(folder,mask.sum(),np.percentile(dz[mask],[50,95]),np.mean(dz[mask]>.15))
 g=np.load(folder+'/processed_map.npz')['grid']
 for lo1,hi1 in [(0,30),(30,200),(200,300),(300,500),(500,542)]:
  v=g[j,i][(ss>=lo1)&(ss<hi1)];print(lo1,hi1,round(100*(v>=99).mean(),2))
shared=(n>=5)&(p75-p25<.10)
for folder in ['.','aligned']:
 l=np.load(folder+'/terrain7/layers.npz')
 shared &=l['near'].ravel()[u]&(l['roughness'].ravel()[u]<.05)
for folder in ['.','aligned']:
 l=np.load(folder+'/terrain7/layers.npz')
 dz=np.abs(l['ground_z'].ravel()[u]-p25)
 print('shared',folder,shared.sum(),np.percentile(dz[shared],[50,95]),np.mean(dz[shared]>.15))
