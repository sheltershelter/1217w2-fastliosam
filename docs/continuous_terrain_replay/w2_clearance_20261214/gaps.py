"""Apply physical clearance thresholds after planning. Does not replan or clear any grid cells."""
from measure import frames,fmt,folder,dump,interpolate,distances,names,cKDTree,np,math,Path,sys
import csv
def point_gaps(xy,h,tree,cell):
    # Beyond 1.25 m between centers, clearance exceeds 0.58 m.
    pairs=cKDTree(xy).sparse_distance_matrix(tree,1.25,output_type='ndarray')
    j=pairs['i']
    dx,dy=(xy[j]-tree.data[pairs['j']]).T
    dist=distances(dx,dy,h[j],cell)
    gaps=np.full(len(xy),1.25-math.hypot(.348,.290)-math.sqrt(2)*cell)
    np.minimum.at(gaps,j,dist)
    return gaps

def analyze(path,tr,solid,unknown,cell):
    length,xy,h=interpolate(path,tr)
    interval=np.linalg.norm(np.diff(xy,axis=0),axis=1)+math.hypot(.348,.29)*np.abs(np.diff(h))
    d=point_gaps(xy,h,solid,cell)
    # The gap is Lipschitz along a linearly interpolated pose interval.
    assert np.all(abs(np.diff(d))<=interval+1e-8)
    lower=max(0.,np.min((d[:-1]+d[1:]-interval)/2))
    un=point_gaps(xy,h,unknown,cell)
    touches=np.flatnonzero((un<=1e-9)&(length<=3))
    return dict(lower_m=round(lower,6),touch_unknown_3m=int(bool(len(touches))),
                first_unknown_s=round(length[touches[0]],4) if len(touches) else '',
                **{'pass_%dcm'%cm:int(lower>=cm*.01) for cm in [10,15,20,25,30]})
def main(tmp):
    with np.load(tmp/'paths.npz') as f: data=dict(f)
    meta=data['meta']
    rows=list(csv.DictReader((folder/'scenarios.csv').open()))
    for idx,stamp,sub,tr,a,r,n,c,g,xy,v,p,res in frames():
        def tree(mask):
            y,x=np.where(mask)
            return cKDTree((np.c_[x,y]+.5)*res-15)
        hard=tree(r>=99);unknown=tree(r<0)
        for i in np.flatnonzero(meta[:,1]==stamp):
            for k,name in enumerate(names):
                row=rows[i*len(names)+k]
                assert row['variant']==name and row['time']==fmt(stamp)
                if row['full_m']:
                    row.update(analyze(data['p%d_%d'%(i,k)],tr,hard,unknown,res/2))
                    assert row['lower_m']<=float(row['full_m'])+1e-5
    dump('scenarios.csv',rows)
    stats=[]
    for name in names:
        v=[row for row in rows if row['variant']==name]
        for cm in [10,15,20,25,30]:
            selected=[a for a in v if a.get('pass_%dcm'%cm)==1]
            stats.append(dict(variant=name,margin_cm=cm,eligible=len(selected),
                         touch_unknown_3m=sum(a['touch_unknown_3m'] for a in selected),
                         **{'g%d'%i:sum(int(a['goal'])==i for a in selected) for i in range(1,7)}))
    dump('thresholds.csv',stats)
    for name in names:
        print(name,[a['eligible'] for a in stats if a['variant']==name],next(a for a in stats if a['margin_cm']==20 and a['variant']==name))
    for t in [10,15,20,25,30]:
        key='pass_%dcm'%t
        passed=[row for row in rows if row['variant']=='raw' and row.get(key)==1]
        orig={(row['time'],row['angle']) for row in rows if row['variant']=='w2' and row.get(key)==1}
        extra=[row for row in passed if (row['time'],row['angle']) not in orig]
        print(t,len(extra),sum(a['touch_unknown_3m'] for a in extra),'lost',len(orig)-len(passed)+len(extra))
if __name__=='__main__':main(Path(sys.argv[1]))
