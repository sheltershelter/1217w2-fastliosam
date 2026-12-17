from data import *
from pathlib import Path
root=Path('terrain6');L=np.load(root/'layers.npz');g=np.load(root/'trial.npz')['grid']
boxes=[(49,55,44,51.5),(52,58,18,25.5),(68.5,73.5,19,27),(68,73,28,35.5),(67,75,46,51)]
zmax=np.full(a.size,-np.inf);np.maximum.at(zmax,idx,Z)
ids=np.flatnonzero((zmax-lo>=1.5)&(np.bincount(idx,minlength=a.size)>=8))
xs=x+(ids%w+.5)*r;ys=y+(ids//w+.5)*r
allids=[]
for x0,x1,y0,y1 in boxes:
 sel=ids[(xs>x0)&(xs<x1)&(ys>y0)&(ys<y1)];allids.extend(sel)
 print(len(sel),L['pos_obs'].ravel()[sel].sum(),(g.ravel()[sel]>=99).sum())
print('total',len(allids),L['pos_obs'].ravel()[allids].sum(),(g.ravel()[allids]>=99).sum())
np.savetxt(root/'walls.csv',np.c_[x+(np.array(allids)%w+.5)*r,y+(np.array(allids)//w+.5)*r,L['pos_obs'].ravel()[allids],g.ravel()[allids]],header='x,y,source,cost',comments='',delimiter=',',fmt='%.3f')
