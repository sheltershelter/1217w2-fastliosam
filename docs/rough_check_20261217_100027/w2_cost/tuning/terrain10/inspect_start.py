from data import *
from pathlib import Path
L=np.load('terrain7/layers.npz'); V=np.load('terrain9/vote.npz')
b=[]
for f in Path('terrain6').glob('near*.npy'):
 ar=np.load(f,mmap_mode='r');ids=ar[0].astype(int)
 b.append(ar[:,(abs(ids//w-428)<=12)&(abs(ids%w-610)<=24)])
ids,d,mn,med,mx,hi,n,vx,vy,t0=np.concatenate(b,axis=1)
ids=ids.astype(int)
train=t0%5!=2
def count(mask):return np.bincount(ids[mask],minlength=a.size).reshape(a.shape)
rear=(vx<0)&(abs(vy)<1.4)
flat=(mx-mn<.09)&(med<-.22)&(med>-.52)
window=np.s_[423:434,600:616]
if __name__=='__main__':
 for z in [count(train&flat),count(train&(mx>-.2)&~rear),L['vertical'],V['hard']]:print(z[window].astype(int))
 print('ranges',t0.min(),t0.max())
