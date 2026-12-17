from inspect_start import *
import csv
root=Path('terrain10')
dx=x+(ids%w+.5)*r;dy=y+(ids//w+.5)*r
track=np.full(400,np.nan)
with open(root/'track.csv','w') as fp:
 wr=csv.writer(fp);wr.writerow(['frame','x','y','vx','vy'])
 for u in range(210):
  b=train&(abs(t0-u)<=4)&(mx>.1)&rear&(vx>-3.5)
  if b.any():
   track[u]=np.median(dx[b])
   wr.writerow([u,*[round(np.median(z[b]),3) for z in [dx,dy,vx,vy]]])
# fit plane to repeated flat patches in the startup area, one sample per cell
roi=(abs(dx)<4.6)&(abs(dy)<1.6)
obs=train&roi&flat
def basis(xx,yy):return np.c_[xx,yy,np.ones_like(xx)]
keys=np.unique(ids[obs]);sample=[]
for key in keys:
 b=obs&(ids==key)
 if b.sum()>=6:sample.append([dx[b][0],dy[b][0],np.median(med[b])])
sx,sy,sz=np.array(sample).T
coef=np.linalg.lstsq(basis(sx,sy),sz,rcond=None)[0]
print('plane',coef,len(sz),'p95 error',np.percentile(abs(basis(sx,sy)@coef-sz),95))
level=basis(dx,dy)@coef
rk,rt,rz=np.load(root/'rays.npy').T
out=[]
for key in np.unique(ids[roi]):
 b=ids==key;xx,yy=dx[b][0],dy[b][0];row,col=divmod(key,w)
 hiobs=b&train&(mx>level+.15)
 event=hiobs&rear&(vx>-3.5)&(abs(dx-track[t0.astype(int)])<=.8)
 end=int(t0[hiobs].max(initial=-1))
 ground=b&(abs(med-level)<.075)&(mx-mn<.09)
 late=ground&(t0>end)
 hits=(rk==key)&(rt>end)&(rz==-.24)&(rt%5!=2)
 veto=(hiobs&~event&(n>=2)).sum()>=2 or (b&train&(mn<level-.15)).any() or L['vertical'][row,col]
 direct=(late&train).sum()>=3 and not veto
 out.append((row,col,xx,yy,end,event.sum(),(late&train).sum(),(late&~train).sum(),hits.sum(),veto,direct,np.median(med[late&train]) if direct else np.nan))
np.savetxt(root/'cells.csv',out,fmt='%.4f',delimiter=',',header='row,col,x,y,last_high,transient,late_train,late_test,rays,veto,direct,z',comments='')
rows,cols,xx,yy,last,moving,late,audit,ray,veto,direct,z=np.array(out).T
loc=(rows.astype(int),cols.astype(int))
base=V['hard'];orig=V['grid']
mask=(abs(yy)<1.22)&(xx>-1.6)&(xx<4.3)&(veto==0)
valid=mask&(direct>0)
patch=np.zeros(a.shape,bool);patch[loc]=valid
support=nd.convolve(patch.astype(int),np.ones((5,5),int))[loc]
for name,ok in [('direct',valid),('ray',valid|(mask&(support>=10)&(moving>=2)&(ray>=3))),('probe',valid|(mask&(support>=10)&(moving>=2)))]:
 clear=np.zeros(a.shape,bool);clear[loc]=ok
 hard=base&~clear
 g=orig.copy()
 released=(orig==100)&~nd.binary_dilation(hard)&clear
 g[released]=70
 # Only remove old inflation where underlying source was absent and observations also support ground.
 dist=nd.distance_transform_edt((g>=0)&(g<99))*r
 print(name,'removed',sum(base[loc]&ok),'released',released.sum(),'start',g[428,605],dist[428,605],'no late',sum((late==0)&released[loc]),'audit ground',sum((audit>0)&released[loc]))
 print(g[424:433,601:611])
 np.savez_compressed(root/(name+'.npz'),grid=g,hard=hard,xy=m['xy'],res=r,frame=m['frame'])
