"""Independent scene A/B. Never change the hard grid for the score-only intervention."""
from inspect_maps import *
import replay as r
from measure import distances,interpolate
from scipy.ndimage import binary_dilation
import math
coords=np.indices((100,100))[::-1].reshape(2,-1).T+.5
res=float(np.float32(.3))
X,Y=((coords-.5)*res-15).T
hits=np.load(H/'hits.npy')
def mask(i):
 grid,raw=maps[i,2]
 tag=(raw>=99)&(hits[i]>=3)&(((coords[:,0]*res-15)<-.6)&((coords[:,0]*res-15)>=-2.5)&(abs(coords[:,1]*res-15)<=1.5)).reshape(100,100)
 unique=binary_dilation(tag)&~binary_dilation((raw>=99)&~tag)&(grid>=99)
 return tag,unique
def limits(grid,mask,stamp,hold):
 hard=(grid.ravel()>=99)&~mask.ravel()
 side=np.any(hard&(X+res>-.42)&(X<3)&(Y<.6)&(Y+res>-.6))
 ahead=np.min(X[hard&(X+res>.625)&(X<9)&(Y<.75)&(Y+res>-.75)],initial=9.)
 if side or ahead<3:hold=stamp+10**9
 limit=.8
 if ahead<9:
  delay=.45*.35
  limit=min(limit,max(.4,np.sqrt(delay**2+.4**2+.7*max(0.,ahead-.625-1.7))-delay))
 if stamp<hold:limit=.4
 return int(side),round(ahead,5),round(limit,6),hold
def limits_ab(grid,tag,stamp,hold):
 out={}
 for k in range(2):
  side,ahead,cap,hold[k]=limits(grid,tag if k else np.zeros_like(tag),stamp,hold[k])
  out.update({a+str(k):v for a,v in zip(['side','ahead','cap'],[side,ahead,cap])})
 return out
def inputs():
 rows=[];hold=[0,0]
 for i,t in enumerate(ts):
  tag,unique=mask(i)
  rows.append(dict(time=timekey(t),tag_cells=tag.sum(),unique=unique.sum(),**limits_ab(maps[i,2,0],unique,t,hold)))
 write('native_limits.csv',rows)
 records=[];frames=list(r.frames())
 with (H/'in').open('w') as out:
  for j,((goal,stamp,sub,degrees),line) in enumerate(r.lines()):
   idx,s,_,tr,actual,raw,terrain,c,g,xy,vehicle,p,step=frames[j//5]
   assert idx==goal and s==stamp and step==res
   i=bytime[r.fmt(stamp)]
   tag,unique=mask(i)
   parts=line.split();b=11+2*int(parts[10]);angle=float(parts[2])
   old=(((coords*res-15)@r.rotation(angle).T+c-[tr.translation.x,tr.translation.y])@r.rotation(r.yaw(tr.rotation))+15)/res
   valid=np.all((old>=0)&(old<100),axis=1)
   x,y=np.floor(old[valid]).astype(int).T
   def project(grid,fill=-1):
    a=np.full(10000,fill,int);a[valid]=grid[y,x];return a
   assert np.array_equal(project(actual),np.array(parts[b:b+10000],int))
   baseline=project(maps[i,1,0]);candidate=project(maps[i,2,0])
   tagged=project(unique,0).astype(bool);ids=np.flatnonzero(tagged)
   assert np.all(candidate[tagged]>=99)
   parts[b:b+10000]=map(str,baseline.tolist())
   print(j,' '.join(parts[:-10000]),*candidate.tolist(),len(ids),*ids,file=out)
   records.append(dict(id=j,goal=idx,time=timekey(ts[i]),deg=degrees,tag_cells=tag.sum(),unique=len(ids),**limits_ab(candidate,tagged,ts[i],[0,0])))
 assert len(records)==405
 write('scenes.csv',records)
def separation(path,tr,tag):
 _,xy,h=interpolate(path,tr)
 centers=(np.argwhere(tag)[:,::-1]+.5)*.30-15
 if not len(centers):return np.nan
 dx,dy=(xy[:,None,:]-centers[None,:,:]).reshape(-1,2).T
 # Bound corner displacement to the nearer endpoint of each interpolation interval.
 bound=np.max(np.linalg.norm(np.diff(xy,axis=0),axis=1)+.454*abs(np.diff(h)))/2
 return round(float(distances(dx,dy,np.repeat(h,len(centers))).min()-bound),5)
def results():
 frames=list(r.frames());out={};rows=read(here/'scenes.csv')
 for line in (H/'results').read_text().splitlines():
  p=line.split()
  if p and p[0].isdigit():out[int(p[0]),int(p[1])]=(p[2],np.array(p[3:],float).reshape(-1,3))
 assert len(out)==1215
 ref=[row for row in read(here.parent/'w2_clearance_20261214/scenarios.csv') if row['variant']=='w2']
 for j,row in enumerate(rows):
  tr=frames[j//5][3];tag,_=mask(bytime[row['time']])
  assert ref[j]['time']==row['time'] and ref[j]['angle']==row['deg']
  (s,a),(t,b),(u,c)=[out[j,k] for k in range(3)]
  row.update(recorded_solver=ref[j]['result'],source=s,gated=t,score_only=u,gate_path_change=int(not np.array_equal(a[1:],b[1:])),score_path_change=int(not np.array_equal(b[1:],c[1:])))
  row.update(speed='',score_delta='',gap_m='',alternative_gap_m='',cap_delta='')
  if len(b):
   speed,score,alt=b[0]
   row.update(speed=speed,score_delta=round(score-alt,8),gap_m=separation(b[1:],tr,tag),
              cap_delta=round(min(speed,float(row['cap1']))-min(speed,float(row['cap0'])),6))
  if len(c):row.update(alternative_gap_m=separation(c[1:],tr,tag))
 write('comparison.csv',rows)
 print(Counter((x['recorded_solver'],x['source'],x['gated'],x['score_only']) for x in rows))
 for subset in [read(here/'native_limits.csv'),rows,[x for x in rows if x['speed']!='']]:
  print(len(subset),Counter((x['cap0'],x['cap1'])for x in subset).most_common(6))
  for key in ['side','ahead','cap']:print(key,sum(x[key+'0']!=x[key+'1'] for x in subset))
 for k in ['score_path_change','gate_path_change','score_delta','gap_m','alternative_gap_m','cap_delta']:
  a=np.array([float(x[k]) for x in rows if x[k]!=''])
  print(k,len(a),np.sum(a>1e-6),np.nanmin(a),np.nanmax(a))
if __name__=='__main__':
 if sys.argv[2]=='prepare':inputs()
 else:results()
