from data import *
from scipy.spatial import cKDTree
import json
for k in ['1608','141441']:
 m=next(read(k,grid))[2]
 a=np.array(m.data).reshape(m.info.height,m.info.width)
 orig=np.array([m.info.origin.position.x,m.info.origin.position.y])
 tree=cKDTree(orig+.2*(np.argwhere(a>=99)[:,::-1]+.5))
 w=m.info.width//5
 d=np.genfromtxt(k+'_comparison.csv',delimiter=',',names=True)
 pathrows=d[d['goal']>0]
 r={}
 for j in np.unique(pathrows['id']).astype(int):
  y,x=divmod(j,w)
  b=a[y*5:y*5+5,x*5:x*5+5]
  z=pathrows[pathrows['id']==j]
  r[str(j)]=dict(known=int(sum(b.ravel()>=0)),max_cost=int(b.max()),nearest_hard_center_m=round(tree.query(orig+[x+.5,y+.5])[0],3),hits=int(sum(z['risk'])),observations=len(z))
 print(k,'maxcost',max(v['max_cost'] for v in r.values()),'min known',min(v['known'] for v in r.values()),'risk',[(i,v) for i,v in r.items() if v['hits']])
 Path(k+'_static.json').write_text(json.dumps(r,indent=2))
