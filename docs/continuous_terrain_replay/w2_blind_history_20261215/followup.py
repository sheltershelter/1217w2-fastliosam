"""Look ahead only for a contradiction audit, never for a release decision."""
from review import *

tmp=Path(sys.argv[1])
with (tmp/'main.pkl').open('rb') as stream:
    pose,_,_,_,rays,_=pickle.load(stream)
data=np.load(tmp/'main_ab.npz')
grids=data['grids']
base=data['base']
stamps=list(pose)
records=[]
for i,y,x in np.argwhere(grids[2]!=base):
    t=stamps[i]
    R,o,_=pose[t]
    center=np.array([(x-49.5)*.30,(y-49.5)*.30])
    first=None
    dmin=10.
    for s in stamps[i+1:]:
        if s-t>5e9:break
        rot,offset,_=pose[s]
        pts=rays[s]
        # Rotate both physical returns and their ground projections back to the old cell.
        p=(pts@rot.T+offset-o)@R
        projected=(pts[:,:2]@rot[:2,:2].T+offset[:2]-.1225*rot[:2,2]-o[:2]+.1225*R[:2,2])@np.linalg.inv(R[:2,:2]).T
        d=min(distance(p[:,:2],center).min(initial=10.),distance(projected,center).min(initial=10.))
        dmin=min(dmin,d)
        if first is None and d<=.10:first=(s-t)/1e9
    records.append(dict(time=clock(t),frame=i,col=x,row=y,
                        stable=int(grids[3,i,y,x]!=base[i,y,x]),strict=int(grids[0,i,y,x]!=base[i,y,x]),fresh=int(grids[1,i,y,x]!=base[i,y,x]),
                        available_s=round(min(5,(stamps[-1]-t)/1e9),4),
                        first_within_10cm_s=round(first,4) if first is not None else '',
                        closest_5s_m=round(dmin,5)))
write('followup.csv',records)
print('within',Counter((r['col'],r['row']) for r in records if r['first_within_10cm_s']!=''))
print('short',sum(r['available_s']<5 for r in records),'min',min(r['closest_5s_m'] for r in records))
