"""Audit nominal rectangular body clearance in unresampled, timestamp-matched cells."""
from replay import *
from scipy.spatial import cKDTree
from collections import defaultdict
def distances(dx,dy,h,cell=.15):
    # Separating axes of body and cell. For disjoint rectangles take the
    # shortest vertex-to-opposite-rectangle distance, in both directions.
    a,b=.348,.290
    c,s=np.cos(h),np.sin(h)
    u,v=c*dx+s*dy,-s*dx+c*dy
    ac,ass=np.abs(c),np.abs(s)
    hit=((abs(dx)<=cell+a*ac+b*ass)&(abs(dy)<=cell+b*ac+a*ass)&
         (abs(u)<=a+cell*(ac+ass))&(abs(v)<=b+cell*(ac+ass)))
    d=np.full(len(dx),np.inf)
    for p in [-1,1]:
        for q in [-1,1]:
            for x,y,L,W in [(dx+p*a*c-q*b*s,dy+p*a*s+q*b*c,cell,cell),
                            (u+cell*(p*c+q*s),v+cell*(q*c-p*s),a,b)]:
                d=np.minimum(d,np.maximum(abs(x)-L,0)**2+np.maximum(abs(y)-W,0)**2)
    return np.where(hit,0,np.sqrt(d))
def interpolate(path,tr):
    xy=(path[:,:2]-[tr.translation.x,tr.translation.y])@rotation(yaw(tr.rotation))
    h=np.unwrap(path[:,2]-yaw(tr.rotation))
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    assert np.all(np.diff(s)>0)
    u=np.unique(np.r_[s,np.arange(0,s[-1],.02),3.0])
    return u,np.stack([np.interp(u,s,x) for x in xy.T],axis=1),np.interp(u,s,h)
def clearance(path,tr,tree,cell):
    length,xy,h=interpolate(path,tr)
    pairs=cKDTree(xy).sparse_distance_matrix(tree,1.25,output_type='ndarray')
    j=pairs['i']
    dx,dy=(xy[j]-tree.data[pairs['j']]).T
    dist=distances(dx,dy,h[j],cell)
    # For any initial minimum >= 0.57 m, search beyond the first query radius.
    if not len(dist) or np.min(dist[length[j]<=3],initial=np.inf)>=.57:
        pairs=cKDTree(xy).sparse_distance_matrix(tree,3,output_type='ndarray')
        j=pairs['i']
        dx,dy=(xy[j]-tree.data[pairs['j']]).T
        dist=distances(dx,dy,h[j],cell)
    assert min(dist[length[j]<=3])<2.3
    return min(dist[length[j]<=3]),min(dist),length[j[np.argmin(dist)]]
def dump(name,rows):
    with (folder/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
def main(tmp):
    # Closed forms for side, corner, overlap and an orthogonal heading.
    assert np.allclose(distances(np.array([1.,1.,0.,1.]),np.array([0.,1.,0.,0.]),np.array([0.,0.,0.,np.pi/2])),
                       [.502,np.hypot(.502,.56),0,.560])
    with np.load(tmp/'paths.npz') as f:
        data=dict(f)
    meta=data['meta']
    results=data['status'].reshape(len(meta),len(names))
    reference={(int(r['goal']),r['stamp'],int(r['residual'])):r['result'] for r in csv.DictReader((folder.parent/'w2_field_review_20261214/local.csv').open()) if r['map']=='scene'}
    rows=[]; frame_rows=[]
    for idx,stamp,sub,tr,a,r,n,c,g,xy,v,p,res in frames():
        yy,xx=np.indices(a.shape)
        near=np.hypot((xx+.5)*res-15,(yy+.5)*res-15)<=2.5
        hard=r>=99
        extra=(a>=99)&~hard
        assert np.all((a>=99)[hard])
        rec=dict(goal=idx,time=fmt(stamp),near=int(near.sum()),raw=int((hard&near).sum()),
            final=int(((a>=99)&near).sum()),unknown_added=int((extra&near&(r<0)).sum()),
            known_added=int((extra&near&(r>=0)).sum()))
        frame_rows.append(rec)
        y,x=np.where(hard)
        tree=cKDTree((np.c_[x,y]+.5)*res-15)
        for i in np.flatnonzero(meta[:,1]==stamp):
            # Audit resampling independently on the same frozen pose used by the solver.
            angle=math.remainder(g-math.copysign(1,wrap(g-v[2]))*math.radians(meta[i,3]),math.tau)
            centers=(np.indices((100,100))[::-1].reshape(2,-1).T+.5)*res-15
            delta=c-[tr.translation.x,tr.translation.y]
            old=((centers@rotation(angle).T+delta)@rotation(yaw(tr.rotation))+15)/res
            valid=np.all((old>=0)&(old<100),axis=1)
            ix,iy=np.floor(old[valid]).astype(int).T
            projected=cKDTree(centers[valid][hard[iy,ix]])
            from types import SimpleNamespace
            pose=SimpleNamespace(translation=SimpleNamespace(x=c[0],y=c[1]),rotation=SimpleNamespace(
                x=0,y=0,w=math.cos(angle/2),z=math.sin(angle/2)))
            for k,name in enumerate(names):
                state=results[i,k]
                row=dict(goal=idx,time=fmt(stamp),subset=int(sub),angle=int(meta[i,3]),variant=name,result=state)
                if sub and k==0:assert reference[idx,fmt(stamp),int(meta[i,3])]==state
                if state in ('normal','slow'):
                    first,full,s=clearance(data['p%d_%d'%(i,k)],tr,tree,res/2)
                    _,reprojected,_=clearance(data['p%d_%d'%(i,k)],pose,projected,res/2)
                    row.update(resampled_m=round(reprojected,5),first3_m=round(first,5),full_m=round(full,5),station_min_m=round(s,4))
                rows.append(row)
    assert len(rows)==405*len(names)
    dump('scenarios.csv',rows);dump('cells.csv',frame_rows)
    print('cells',len(frame_rows),{k:sum(x[k] for x in frame_rows) for k in list(frame_rows[0])[2:]})
    for k,name in enumerate(names):
        ok=results[:,k]=='normal'
        print(name,ok.sum(),int(ok[meta[:,2]>0].sum()),[int(ok[meta[:,0]==i].sum()) for i in range(1,7)],Counter(zip(results[:,0],results[:,k])))
        for col in ['first3_m','full_m']:
            gaps=np.array([r[col] for r in rows if r['variant']==name and col in r])
            print(col,np.round(np.percentile(gaps,[0,5,50]),3),[int((gaps<=v).sum()) for v in [0,.05,.10,.18]])
if __name__=='__main__':main(Path(sys.argv[1]))
