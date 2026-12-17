from data import *
from pathlib import Path
root=Path('terrain2')
p=np.load(root/'planes.npz');plane=p['plane'].reshape(-1,3)
v=np.load(root/'verified.npz')['grid'];weak=np.load(root/'final.npz')['weak']
raw=np.load('raw/processed_map.npz')['grid']
seed=(raw>=99)&~weak
expanded=nd.binary_dilation(seed,nd.generate_binary_structure(2,1),iterations=2)
west=(xy[:,0]>34)&(xy[:,0]<38)&(xy[:,1]>30)&(xy[:,1]<48)
for label,mask in [('source',seed),('buffer',expanded&~seed),('other',(v>=99)&~expanded),('soft',v<99)]:
 print(label,round(mask[j,i][west].sum()*.02,2))
tr=np.loadtxt(src+'/trajectory_map.csv',skiprows=1,delimiter=',')
blocks=[]
for b in [*root.glob('block*.npy'),*root.glob('check*.npy')]:
 q=np.load(b);ids=q[0].astype(int);xx=x+(ids%w+.5)*r;yy=y+(ids//w+.5)*r
 keep=(abs(xx-36)<1.25)&(yy>30)&(yy<48)&np.isfinite(plane[ids,2])
 if keep.any():blocks.append(q[:,keep])
ids,mn,mx,l,u,fold,ts=np.concatenate(blocks,axis=1);ids=ids.astype(int)
xx=x+(ids%w+.5)*r;yy=y+(ids//w+.5)*r
xs,ys=[np.interp(ts,tr[:,0]-tr[0,0],t) for t in tr[:,1:3].T]
ds=np.hypot(xx-xs,yy-ys);g=plane[ids,2]
for label,mask in [('all',ts>0),('up',u-g>.13),('down',g-l>.115),('gap',(mx-mn>=.15)&(mx-mn<.8))]:
 print(label,mask.sum(),np.histogram(ds[mask],np.arange(1,11))[0],np.round(np.percentile((u-g)[mask],[10,50,90]),2))
for Y0 in [30,35,40,45]:
 vals=v[int((Y0-y)/r),int((31-x)/r):int((41-x)/r)]
 print(Y0,sum(vals>=99),sum(vals<0),max(np.diff(np.flatnonzero(np.diff(np.r_[False,(vals>=0)&(vals<99),False])).reshape(-1,2),axis=1).flatten(),default=0)*.2)
yaw=np.interp(ts,tr[:,0]-tr[0,0],np.unwrap(Rotation.from_quat(tr[:,4:]).as_euler('xyz')[:,2]))
forward=(xx-xs)*np.cos(yaw)+(yy-ys)*np.sin(yaw)
side=-(xx-xs)*np.sin(yaw)+(yy-ys)*np.cos(yaw)
near=(ds<2)&(u-g>.13)
print('near',np.round(np.percentile(np.stack([forward[near],side[near],u[near]-g[near],ts[near]]),[5,50,95],axis=1),2))
print('front',sum(near&(forward>0)))
# Bracket the high returns with observations of the same cells from farther away.
stable=(mx-g<.105)&(g-mn<.095)&(mx-mn<.11)&(ds>2)
events=(u-g>=.13)|((mx-mn>=.15)&(mx-mn<.8))
cells,rev=np.unique(ids,return_inverse=True);size=len(cells)
def countmask(mask):return np.bincount(rev[mask],minlength=size)
def bounds(mask):
 start=np.full(size,np.inf);end=-start.copy()
 np.minimum.at(start,rev[mask],ts[mask]);np.maximum.at(end,rev[mask],ts[mask])
 return start,end
start,end=bounds(events)
has=countmask(near)>0
only=has&(countmask(events&~((ds<2)&(forward<0)))==0)
pre=countmask(stable&(ts<start[rev]-1))>=3
post=countmask(stable&(ts>end[rev]+1))>=3
during=only&pre&post
print('cells',len(cells),has.sum(),only.sum(),during.sum(),(during&seed.ravel()[cells]).sum())
print('dips',sum(during&(countmask(g-l>=.115)>0)))
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
fig,axs=plt.subplots(1,3,figsize=(14,5.2),gridspec_kw={'width_ratios':[1,1.45,1.5]})
ax=axs[0]
ax.scatter(xx[near],yy[near],c=ts[near],cmap='viridis',s=2)
ax.plot(*xy[west,:2].T,ls='--',c='#ce4528',lw=1)
ax.set(xlabel='map X (m)',ylabel='map Y (m)',title='西侧近距离上凸点随车移动',xlim=(33,39))
ax=axs[1];ax.scatter(side[near],forward[near],c=ts[near],cmap='viridis',s=2)
ax.scatter(0,0,marker='^',s=80,c='#ce4528');ax.set(xlabel='左向 (m)',ylabel='前向 (m)',title='按车辆航向对齐的近距离上凸观测',ylim=(-2.1,.35),xlim=(-1.5,1.5));ax.set_aspect('equal')
ax=axs[2]
select=np.flatnonzero(during&(countmask(g-l>=.115)==0))
key=select[np.argmax(countmask(near)[select])]
k=rev==key
ax.vlines(ts[k],mn[k]-g[k],mx[k]-g[k],color='#96aeae');ax.scatter(ts[k],u[k]-g[k],c=np.where(near[k],'#c44131','#007979'),s=13)
ax.axhline(0,c='gray',lw=.6);ax.set(xlabel='距离轨迹首帧的时间 (s)',ylabel='次高点相对地面高度 (m)',title='单格观测  (%.1f, %.1f) m'%(xx[k][0],yy[k][0]))
fig.tight_layout();fig.savefig(root/'west.png',dpi=160)
clean=during&(countmask(g-l>=.115)==0)
print('clean',clean.sum(),(clean&seed.ravel()[cells]).sum(),'orig',(clean&(raw.ravel()[cells]>=99)).sum())
print('support',sum(seed.ravel()[cells]),sum((raw.ravel()[cells]>=99)))
print('tall_map',sum(p['up'].ravel()[cells[has]]>=.8))
