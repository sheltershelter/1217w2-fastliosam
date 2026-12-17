from data import *
from pathlib import Path
root=Path('terrain3')
p=np.load(root/'planes.npz');plane=p['plane'].reshape(-1,3)
tr=np.loadtxt(src+'/trajectory_map.csv',skiprows=1,delimiter=',')
tt=tr[:,0]-tr[0,0];angles=np.unwrap(Rotation.from_quat(tr[:,4:]).as_euler('xyz')[:,2])
for name,group in [('main','block'),('audit','check')]:
 blocks=[]
 for b in Path('terrain2').glob(group+'*.npy'):
  ar=np.load(b);blocks.append(ar[:,np.isfinite(plane[ar[0].astype(int),2])])
 ids,mn,mx,l,u,fold,ts=np.concatenate(blocks,axis=1);ids=ids.astype(int)
 keys,rev=np.unique(ids,return_inverse=True);size=len(keys)
 def cnt(mask):return np.bincount(rev[mask],minlength=size)
 def bounds(mask):
  start=np.full(size,np.inf);end=-start.copy()
  np.minimum.at(start,rev[mask],ts[mask]);np.maximum.at(end,rev[mask],ts[mask])
  return start,end
 xx=x+(ids%w+.5)*r-np.interp(ts,tt,tr[:,1]);yy=y+(ids//w+.5)*r-np.interp(ts,tt,tr[:,2])
 yaw=np.interp(ts,tt,angles);ds=np.hypot(xx,yy)
 rear=(xx*np.cos(yaw)+yy*np.sin(yaw)<-.7)&(ds<2)&(abs(yy*np.cos(yaw)-xx*np.sin(yaw))<1.15)
 g=plane[ids,2]
 margin=.1*(abs(plane[ids,0])+abs(plane[ids,1]))
 flat=(mx-g<.095+margin)&(g-mn<.09+margin)&(mx-mn<.1+2*margin)
 pit=g-l>=.115+margin
 bump=u-g>=.13+margin
 jump=(mx-mn>=.15+2*margin)&(mx-mn<.8)
 near=rear&(bump|jump)&(mx-g>.25)&~pit
 start,end=bounds(near)
 clean=flat&(ds>2)
 bracket=(cnt(clean&(ts<start[rev]-1))>=3)&(cnt(clean&(ts>end[rev]+1))>=3)
 follow=(cnt(near)>=1)&(end-start<2.5)&bracket
 def persist(event):
  st,en=bounds(event)
  return (cnt(event)>=2)&(en-st>=1.5)
 excluded=follow[rev]&near
 first,last=bounds(flat)
 result=dict(n=cnt(ts>0),flat=cnt(flat),span=last-first,follow=follow,near=cnt(near),pit=persist(pit),high=persist(bump),jump=persist(jump),static=persist(bump&~excluded)|persist(jump&~excluded),drop=cnt(pit),extreme=cnt((mx-g>.16+margin)|(g-mn>.15+margin)))
 def grid(vals):
  q=np.zeros(a.size,dtype=np.float32);q[keys]=vals;return q.reshape(a.shape)
 np.savez_compressed(root/(name+'.npz'),**{k:grid(v) for k,v in result.items()})
 print(name,size,follow.sum(),excluded.sum(),flush=True)
