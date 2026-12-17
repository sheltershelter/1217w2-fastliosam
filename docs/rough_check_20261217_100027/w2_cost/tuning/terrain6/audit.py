from data import *
from pathlib import Path
root=Path('terrain6')
L=np.load(root/'layers.npz');g=np.load(root/'trial.npz')['grid']
raw=np.load('raw/processed_map.npz')['grid']
mask=np.zeros(a.shape,bool);mask[j,i]=True
infl=nd.binary_dilation(mask,nd.generate_binary_structure(2,1),iterations=2)
print('old source',sum((infl&(raw>=99)).ravel()))
def desc(q):
 rows,cols=np.where(q)
 for row,col in zip(rows,cols):
  print('at',round(x+(col+.5)*r,2),round(y+(row+.5)*r,2),'pos neg angle near',*[round(float(L[k][row,col]),2) for k in ['pos_obs','neg_obs','slope','near']])
desc(L['hard']&nd.binary_dilation(mask,nd.generate_binary_structure(2,1)))
pts=np.genfromtxt('terrain5/target21.csv',delimiter=',',skip_header=1)
xx,yy=((pts[:,:2]-[x,y])/r).astype(int).T
print('21 near spread',pts[:,8].min(),pts[:,8].max(),'hard',sum(g[yy,xx]>=99),'neg',sum(L['neg_obs'][yy,xx]))
for label,grid,dist in [('V5',np.load('terrain5/E_review_verified.npz')['grid'],.65),('V6',g,.5)]:
 d=nd.distance_transform_edt((grid>=0)&(grid<99))*r
 print(label,(d[j,i]>=dist).mean())
# wall-like geometric controls, count vertically populated bins in tall connected runs
binned=np.unique(idx.astype(np.int64)*10000+np.floor((Z-lo[idx])/.15).astype(int))
ct=np.bincount(binned//10000,minlength=a.size).reshape(a.shape)
labels,n=nd.label(ct>=9,np.ones((3,3)))
wall=(np.bincount(labels.ravel())[labels]>=20)&(labels>0)
print('wall-like proxy',wall.sum(),(L['pos_obs']&wall).sum(),(L['hard']&wall).sum(),(wall&(g>=99)).sum())
print('s',[(k,round(ss[k],2),xy[k,:2].round(2)) for k in np.flatnonzero(np.diff(np.r_[False,g[j,i]==100,False]))[::2]])
