from split import *
import datetime as dt
from collections import Counter
def timekey(t):
 return dt.datetime.fromtimestamp(int(t)/1e9,dt.timezone(dt.timedelta(hours=8))).strftime('%H:%M:%S.%f')[:-3]
here=Path(__file__).resolve().parent
v=here.parent/'w2_clearance_p2_20261214/unknown_audit'
m=np.load(H/'map_ab.npz')
ts=m['t'];maps=m['maps'];bytime={timekey(t):i for i,t in enumerate(ts)}
def read(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def write(name,rows):
 with (here/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
if __name__=='__main__':
 orig={ns(m):np.array(m.data).reshape(100,100) for m in messages('/grid_cost_map/local_occupancy_grid_map',OccupancyGrid)}
 orig=np.stack([orig[s] for s in ts])
 y,x=np.indices((100,100));roi=(x>=46)&(x<67)&(y>=43)&(y<=56)
 for a,b in [(orig,maps[:,0,0]),(maps[:,0,0],maps[:,1,0]),(maps[:,1,0],maps[:,2,0]),(maps[:,1,1],maps[:,2,1])]:
  diff=b!=a
  print('all',diff.sum(),'post3',diff[3:].sum(),'extra',(diff[3:]&~roi).sum(),'high',np.sum(diff&(a>50)),'highpost',np.sum(diff[3:]&(a[3:]>50)),'diff max',np.max(diff[3:].sum((1,2))))
  print(Counter(zip(a[3:][diff[3:]],b[3:][diff[3:]])).most_common(6))
  print('largest',[(timekey(ts[i]),int(diff[i].sum()))for i in np.argsort(diff.sum((1,2)))[-5:]])
  print('last 5',diff[-5:].sum((1,2)))
 for file in ['first170.csv','all323.csv']:
  rows=read(v/file)
  for layer in (1,0):
   print(file,layer,Counter((r['letter'],*maps[bytime[r['stamp']],:,layer,int(r['row']),int(r['col'])])for r in rows).most_common(15))
 for k in ['installed','source','gated']:
  import re
  result=re.findall(r'pending=(\d+) moving=(\d+) released_dynamic=(\d+) released_reobserved=(\d+)(?: sparse=(\d+))?',(H/(k+'.log')).read_text())
  print(k,len(result),result[-1],np.array([[int(x or 0) for x in r] for r in result]).sum(axis=0))
