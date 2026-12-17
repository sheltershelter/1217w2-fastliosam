from data import *
from pathlib import Path
root=Path('terrain6')
L=np.load(root/'layers.npz')
for xx,yy in [(.18,.07),(1.18,-.13),(35.78,47.67),(35.98,47.87),(35.98,48.07)]:
 c=int((xx-x)/r);row=int((yy-y)/r)
 z0=L['ground_z'][row,col] if False else L['ground_z'][row,c]
 print('AT',xx,yy,round(z0,2))
 print(L['ground_z'][row-1:row+2,c-1:c+2].round(2))
 for part in root.glob('near*.npy'):
  ar=np.load(part,mmap_mode='r');v=ar[:,ar[0]==row*w+c]
  if v.shape[1]:print('rear,front,n,duration',sum(v[7]<0),sum(v[7]>=0),v.shape[1],(v[9,-1]-v[9,0])/10,'z',np.round(np.percentile(v[3],[5,50,95]),2))
