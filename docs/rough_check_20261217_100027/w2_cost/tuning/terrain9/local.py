from data import *
from pathlib import Path
l=np.load('terrain7/layers.npz')
b=[]
for f in Path('terrain6').glob('near*.npy'):
 t=np.load(f,mmap_mode='r')
 b.append(t[:,t[0]==428*w+605])
v=np.concatenate(b,axis=1).T
v=v[v[:,-1].argsort()]
np.savetxt('terrain9/start.csv',v,delimiter=',',fmt='%.3f',header='cell,d,min,median,max,hi,n,vx,vy,frame')
for z in ['floor','top','ground_z','slope','vertical','positive','neg_obs']:print(z,l[z][428,605])
print('start obs',v[::5,1:].round(2))
for z in ['ground_z','hard']:
 print(z,l[z][425:432,602:609].astype(float).round(2))
