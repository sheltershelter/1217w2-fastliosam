from p0 import *
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from collections import defaultdict
def run(k):
 tf={};maps={};plans=[];identity=False;goal=0
 for rx,n,m in read(k,'/tf','/tf_static',grid,local,path):
  if n.startswith('/tf'):
   for tr in m.transforms:
    a=tr.transform.translation;q=tr.transform.rotation
    if (tr.header.frame_id,tr.child_frame_id)==('map','odom'):
     assert (a.x,a.y,a.z,q.w)==(0,0,0,1);identity=True
    if (tr.header.frame_id,tr.child_frame_id)==('odom','veh'):
     tf[stamp(tr)]=(np.array([a.x,a.y]),Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()[:2,:2],rx)
  if n==grid:
   assert m.header.frame_id=='map' and abs(m.info.resolution-.2)<1e-6 and m.info.origin.orientation.w==1
   orig=np.array([m.info.origin.position.x,m.info.origin.position.y])
   fine=np.array(m.data).reshape(m.info.height,m.info.width)
  if n==local:
   assert m.header.frame_id=='veh' and m.info.width==100 and abs(m.info.origin.position.x+15)<1e-5
   maps[stamp(m)]=np.array(m.data).reshape(100,100)
  if n==path:
   if m.poses:
    assert m.header.frame_id=='map'
    goal+=1
    p=np.array([[v.pose.position.x,v.pose.position.y] for v in m.poses])
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    u=np.r_[np.arange(0,s[-1],.05),s[-1]]
    plans.append((rx,goal,cKDTree(np.stack([np.interp(u,s,v) for v in p.T],axis=1))))
   else:plans.append((rx,0,None))
 assert identity
 h,w=np.array(fine.shape)//5
 blocks=fine[:h*5,:w*5].reshape(h,5,w,5).transpose(0,2,1,3).reshape(-1,25)
 size=w*h;coords=np.stack(np.meshgrid(np.arange(w),np.arange(h)),axis=2).reshape(-1,2)+.5+orig
 idx=np.arange(size);hard=(blocks>=99).any(axis=1);known=(blocks>=0).sum(axis=1)
 ts=sorted(tf);track=np.array([tf[t][0] for t in ts])
 rows=[];future=defaultdict(list);hist=np.zeros(size,dtype=np.int64);last=np.zeros(size,dtype=np.int64)
 def cells(p):
  xy=np.floor(p[:,:2]@rot.T+pos-orig).astype(int)
  ok=((xy>=0)&(xy<[w,h])).all(axis=1)
  return p[ok],xy[ok,1]*w+xy[ok,0]
 def cnt(a):return np.bincount(a,minlength=size)
 for t,g,o,same in streams(k):
  assert same
  if t not in tf:continue
  pos,rot,rx=tf[t];v=(coords-pos)@np.linalg.inv(rot.T)
  x,y=v.T;r=np.max(abs(v),axis=1)
  if t in maps:
   # Aggregate 0.3 m grid centers into same 1 m blocks once the vehicle approaches.
   yy,xx=np.mgrid[0:100,0:100]
   loc=np.stack([xx.ravel(),yy.ravel()],axis=1)*.3-14.85
   a=maps[t].ravel();near=(np.max(abs(loc),axis=1)<8)&(a>=0)
   def project(mask):return cnt(cells(loc[mask])[1])
   seen=project(near);hit=project(near&(a>=99))
   for j in idx[(r<7.5)&(seen>=3)]:future[j].append((t,int(hit[j]>0)))
  plan=next(((i,tree) for time,i,tree in reversed(plans) if time<=t),(0,None))
  far=(r>=15)&(r<30)
  strip=far&(x>=15)&(abs(y)<2)
  corridor=np.zeros(size,bool)
  if plan[0]:corridor[far]=plan[1].query(coords[far])[0]<=2
  ahead=track[np.searchsorted(ts,t):]
  driven=np.zeros(size,bool)
  if k=='1608':driven[far]=cKDTree(ahead).query(coords[far])[0]<=2
  g,gi=cells(g);o,oi=cells(o)
  b=low(g);ob=obstacle(o)
  anypt=cnt(gi)+cnt(oi)>0;ng=cnt(gi[b]);no=cnt(oi[ob])
  valid=support(g[b],gi[b],size);risk=no>=3
  hist[valid]=t;last[risk]=t
  for j in idx[strip|corridor|driven]:
   rows.append([t,j,*coords[j],plan[0] if corridor[j] else 0,strip[j],driven[j],known[j],hard[j],anypt[j],ng[j],valid[j],risk[j],t-hist[j]<=2e9,t-last[j]<=2e9])
 names='stamp id x y goal strip driven known hard any ground spread risk recent_ground recent_risk'.split()
 with open(k+'_comparison.csv','w') as f:
  wr=csv.writer(f);wr.writerow(names)
  for row in rows:wr.writerow([int(v) if isinstance(v,np.bool_) else v for v in row])
 result={'tf':len(tf),'local_matched':len(set(maps)&set(tf)),'goals':goal,'tf_latency_ms_p50_p95':np.percentile([(tf[t][2]-t)/1e6 for t in ts],[50,95]).round(1).tolist()}
 a=np.array(rows);d=dict(zip(names,a.T))
 for name,mask in [('path',d['goal']>0),('forward',d['strip']>0),('traveled',d['driven']>0)]+[(str(i),d['goal']==i) for i in range(1,goal+1)]:
  if not mask.any():result[name]={'samples':0};continue
  u={n:z[mask] for n,z in d.items()}
  ids=u['id'].astype(int);uniq=np.unique(ids)
  risk=u['risk']>0;st=u['hard']>0;sp=u['spread']>0
  def sustained(times):
   return next((t for i,t in enumerate(times) if i>=2 and t-times[i-2]<=500000000),None)
  checks=[]
  for j in uniq:
   z=ids==j;first=int(min(u['stamp'][z]))
   rt=sustained(sorted(u['stamp'][z&risk].astype(np.int64)))
   ft=[(t,b) for t,b in future[j] if t>first]
   if len(ft)<3:continue
   nt=sustained([t for t,b in ft if b])
   checks.append([int(j),bool(hard[j]),bool(rt is not None and rt<ft[0][0]),bool(nt),round((nt-int(rt))/1e9,2) if nt and rt is not None and rt<ft[0][0] else None])
  z=dict(samples=len(ids),frames=len(np.unique(u['stamp'])),cells=len(uniq),static_known_pct=round(u['known'].mean()*4,3),static_full_pct=round(100*np.mean(u['known']==25),3),static_hard_cells=int(sum(hard[uniq])),any_pct=round(100*u['any'].mean(),3),ground_pct=round(100*np.mean(u['ground']>=1),3),spread_pct=round(100*sp.mean(),3),risk_pct=round(100*risk.mean(),3),recent_spread_pct=round(100*u['recent_ground'].mean(),3),recent_risk_pct=round(100*u['recent_risk'].mean(),3),new_ground_empty_cells=len(np.unique(ids[sp&(u['known']==0)])),new_risk_cells=len(np.unique(ids[risk&~st])),risk_cells=len(np.unique(ids[risk])),persistent_new=sum(sustained(sorted(u['stamp'][(ids==j)&risk])) is not None for j in uniq if not hard[j]),checked=len(checks),later_hard=sum(c[3] for c in checks),static_confirm=sum(c[1] and c[3] for c in checks),extra_confirm=sum(not c[1] and c[2] and c[3] for c in checks),extra_unconfirmed=sum(not c[1] and c[2] and not c[3] for c in checks))
  result[name]=z
  if name in ['path','forward','traveled']:
   print(k,name,z,flush=True)
   Path(k+'_'+name+'_checks.json').write_text(json.dumps(checks))
 Path(k+'_summary.json').write_text(json.dumps(result,indent=2))
for k in sys.argv[1:]:run(k)
