from data import *
import sys,csv,json
cache=Path('/tmp/scout_p0_1215')
def streams(k):
 if k=='1608':
  buf={}
  for rx,n,m in read(k,allp,ground,obs):
   t=stamp(m);b=buf.setdefault(t,{})
   b[n]=points(m)
   if len(b)==3:
    assert np.array_equal(b[allp],np.vstack((b[obs],b[ground])))
    yield t,b[ground],b[obs],1
    del buf[t]
  assert not buf
 else:
  files={int(f.stem):f for f in (cache/k).glob('*.npz')}
  if k in ['141441','141201']:
   for rx,n,m in read(k,allp):
    t=stamp(m)
    if t not in files:continue
    with np.load(files[t]) as f:g,o=f['g'],f['o']
    yield t,g,o,int(np.array_equal(points(m),np.vstack([o,g])))
  else:
   for t,f in sorted(files.items()):
    with np.load(f) as v:yield t,v['g'],v['o'],-1
def low(p):
 return (p[:,2]>=-.4225)&(p[:,2]<=.4775)
def support(p,ids,size):
 x,y=p[:,:2].astype(float).T
 n=np.bincount(ids,minlength=size)
 def avg(z):return np.bincount(ids,z,minlength=size)/np.maximum(n,1)
 a=avg(x*x)-avg(x)**2;b=avg(y*y)-avg(y)**2;c=avg(x*y)-avg(x)*avg(y)
 return (n>=3)&((a+b-np.hypot(a-b,2*c))/2>=.05**2)
def strip(p):
 x,y,z=p.T
 p=p[(x>=5)&(x<30)&(y>=-2)&(y<2)]
 return p,(np.floor(p[:,0]).astype(int)-5)*4+np.floor(p[:,1]).astype(int)+2
def obstacle(p):
 return (p[:,2]>=.0275)&(p[:,2]<=.8775)
def analyze(k):
 def count(ids):return np.bincount(ids,minlength=100)
 rows=[]
 for t,g,o,same in streams(k):
  g,i=strip(g);o,j=strip(o);l=low(g)
  m=np.stack([count(i)+count(j)>0,count(i)>0,count(i[l])>0,count(i[l])>=3,support(g[l],i[l],100),count(j[obstacle(o)])>=3])
  rows.append([t,same,*m.reshape(6,5,20).sum(axis=2).flatten()])
 cols=['any','ground','band','three','spread','obstacle']
 with open(k+'_strip.csv','w') as f:
  w=csv.writer(f);w.writerow(['stamp_ns','xyz_equal']+[c+str(d) for c in cols for d in range(5,30,5)]);w.writerows(rows)
 a=np.array(rows)[:,2:].reshape(-1,6,5)
 res=dict(n=len(rows),equal=sum(r[1]==1 for r in rows),pct=dict(zip(cols,(a.mean(axis=0)*5).round(3).tolist())),empty_pct=dict(zip(cols,((a==0).mean(axis=0)*100).round(3).tolist())))
 print(k,res['n'],res['equal'],res['pct'],flush=True)
 Path(k+'_strip.json').write_text(json.dumps(res,indent=2))
if __name__=='__main__':
 for k in sys.argv[1:]:analyze(k)
