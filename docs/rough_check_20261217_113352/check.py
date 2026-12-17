from data import *
g=np.load('processed_map.npz')['grid']
l=np.load('terrain7/layers.npz')
order=np.lexsort((Z,idx));u,f,n=np.unique(idx[order],return_index=True,return_counts=True)
p25=Z[order[f+n//4]];p75=Z[order[f+3*n//4]]
ok=(n>=5)&(p75-p25<.10)&(l['near'].ravel()[u])&(l['roughness'].ravel()[u]<.05)
dz=np.abs(l['ground_z'].ravel()[u]-p25)
print('ground cells',ok.sum(),'abs median and p95 m',np.percentile(dz[ok],[50,95]))
values=g[j,i]
d=nd.distance_transform_edt((g>=0)&(g<99))*r
print('start,end clearance',d[j[[0,-1]],i[[0,-1]]])
ed=np.diff(np.r_[0,values==100,0])
runs=sorted(zip(np.flatnonzero(ed==1),np.flatnonzero(ed==-1)),key=lambda q:q[0]-q[1])
for b,e in runs[:5]:
 mid=(b+e)//2; ix=j[mid],i[mid]
 print('s',ss[b],ss[e-1]+.02,xy[mid,:2].round(2),'pos,neg,slope,source',l['pos_obs'][ix],l['neg_obs'][ix],np.round(l['slope'][ix],1),np.load('terrain9/vote.npz')['hard'][ix])
