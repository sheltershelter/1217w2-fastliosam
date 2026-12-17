from data import *
from pathlib import Path
plane=np.load('terrain2/planes.npz')['plane'].reshape(-1,3)
vote=np.zeros((2,6,a.size),np.uint16)
earliest=np.full((2,4,a.size),np.inf);latest=-earliest.copy()
for block in Path('terrain2').glob('block*.npy'):
 ids,mn,mx,l,u,fold,stamp=np.load(block)
 ids=ids.astype(int)
 ground=plane[ids,2];valid=np.isfinite(ground)
 for test in (0,1):
  use=valid&((fold==2)==test)
  stable=(mx-ground<.105)&(ground-mn<.095)&(mx-mn<.11)
  for k,mask in enumerate([valid,stable,u-ground>=.13,ground-l>=.115,(mx-mn>=.15)&(mx-mn<.8),(mx-ground>=.15)|(ground-mn>=.15)]):
   np.add.at(vote[test,k],ids[use&mask],1)
  for j0,event in enumerate([stable,u-ground>=.13,ground-l>=.115,(mx-mn>=.15)&(mx-mn<.8)]):
   sel=use&event
   np.minimum.at(earliest[test,j0],ids[sel],stamp[sel]);np.maximum.at(latest[test,j0],ids[sel],stamp[sel])
np.savez_compressed('terrain2/evidence.npz',votes=vote.reshape(2,6,h,w),span=np.maximum(0,latest-earliest).reshape(2,4,h,w))
