"""Offline shadow check only. Reconsider a veto on the neighbor, never on the source cell."""
from collections import Counter
from pathlib import Path
import csv, datetime, math, pickle, sys
import numpy as np

ROOT = Path(__file__).resolve().parent
ORIGIN = np.array([-.003, 0., .5525])
STAMP = datetime.timezone(datetime.timedelta(hours=8))

def clock(t):
    return datetime.datetime.fromtimestamp(t/1e9, STAMP).strftime('%H:%M:%S.%f')[:-3]

def write(file,rows):
    with (ROOT/file).open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=rows[0].keys(),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)

def distance(xy,center):
    return np.linalg.norm(np.maximum(np.abs(xy-center)-.15,0),axis=1)

def support_distance(a,R,o,center):
    # 2-D coordinates in the current cell's ground-plane basis. Check both
    # physical and ground-projected points. Lower bound using minimum singular value.
    A=R[:2,:2]
    scale=np.linalg.svd(A,compute_uv=False)[-1]
    if scale<.98:return np.zeros(len(a))
    to_local=np.linalg.inv(A).T
    def gap(points):
        return distance((points-o[:2]+.1225*R[:2,2])@to_local,center)
    return np.minimum(gap(a[:,:2]),gap(a[:,3:5]))*scale

def through(p,anchors):
    # Each positive requires three different directions within a 3 cm tube,
    # ending at least 30 cm farther than the old physical return.
    ray=p-ORIGIN
    ranges=np.linalg.norm(ray,axis=1)
    ok=[]
    for target in anchors-ORIGIN:
        length=np.linalg.norm(target)
        if length<.30:
            ok.append(False)
            continue
        unit=target/length
        valid=ranges>length+.30
        u=ray[valid]/ranges[valid,None]
        chord=np.linalg.norm(u-unit,axis=1)*length
        near=u[chord<=.03]
        ok.append(len(near)>=3 and len(np.unique(np.round(near,5),axis=0))>=3)
    return np.array(ok,bool)

def recent(votes):
    return bool(len(votes)==5 and votes[-1] and sum(votes)>=3)

def source(points,hits,blocked):
    hits=[(t,n) for t,n in hits if t<=blocked]
    if len(set(t for t,n in hits))<3 or min(n for t,n in hits)<3:
        return None
    if not len(points) or np.min(points[:,5])<.30:
        return None
    # Height quartiles are chosen from measured returns, never interpolated centroids.
    q=np.quantile(points[:,5],[.25,.5,.75])
    if q[-1]-q[0]<.20:return None
    return points[[np.argmin(abs(points[:,5]-v)) for v in q],:3]

def check_history(min_gap,count,z):
    if min_gap<=.03:return 'direct_or_close'
    if count>2:return 'dense_edge'
    if z<.30:return 'low_edge'
    return 'review'

def evaluate(tmp,name):
    with (tmp/(name+'.pkl')).open('rb') as f:
        pose,cand,obs,hard,rays,total=pickle.load(f)
    stamps=list(pose)
    index={t:i for i,t in enumerate(stamps)}
    source_cache={}
    rows=[]
    grid=np.load(tmp/('map_ab.npz' if name=='main' else 'old/grids.npz'))
    assert np.array_equal(stamps,grid['t'])
    baseline=grid['maps']
    if name=='main':
        assert np.array_equal(baseline[:,0],baseline[:,1])
        raw=baseline[:,0,1]
        baseline=baseline[:,0,0]
    output=np.stack([baseline.copy() for _ in range(3)])
    for (t,y,x),(cost,vs) in sorted(cand.items()):
        i=index[t]
        center=np.array([(x-49.5)*.30,(y-49.5)*.30])
        R,o,ok=pose[t]
        assert ok
        if name=='main':assert raw[i,y,x]==-1
        group=stamps[i-4:i+1]
        status='review'
        if len(group)!=5 or not all(pose[s][2] for s in group) or max(np.diff(group))>200000000:
            status='gap'
        dmin=10.
        edge_count=0
        last=max(v[3] for v in vs)
        anchor_ok=edge_ok=prior_edge=True
        for v in vs:
            key=v[:2]
            blocked=v[3]
            assert t-blocked>=15e9 and v[4]>0 and v[5]==blocked and not v[2] and not v[7]
            cache=(key,blocked)
            if cache not in source_cache:
                a=[z for z in obs[key] if z[0,-1]<=index[blocked]]
                points=np.vstack(a) if a else np.empty((0,7))
                hits=hard[key]
                anchors=source(points,hits,blocked)
                if not any(s==v[4] for s,n in hits):anchors=None
                source_cache[cache]=(points,anchors)
            a,anchors=source_cache[cache]
            if anchors is None:
                status='source_unverified'
                break
            d=support_distance(a,R,o,center)
            dmin=min(dmin,d.min())
            edge=a[d<=.10]
            edge_count+=len(edge)
            reason=check_history(dmin,edge_count,edge[:,5].min(initial=1.))
            if reason!='review':
                status=reason
                break
            if status!='review':break
            targets=np.vstack([anchors,edge[:,:3]])
            votes=[]
            for st in group:
                rot,offset,_=pose[st]
                pts=rays[st]
                # Re-express the current square in each scan for the conflict test.
                query=(pts[:,:2]@rot[:2,:2].T+offset[:2]-.1225*rot[:2,2]-o[:2]+.1225*R[:2,2])@np.linalg.inv(R[:2,:2]).T
                if distance(query,center).min(initial=10.)<=.10:
                    status='near_return'
                    break
                votes.append(through(pts,(targets-offset)@rot))
            if status!='review':break
            anchor_ok &= recent([all(a[:3]) for a in votes])
            edge_ok &= recent([all(a[3:]) for a in votes])
            if len(edge):
                prior_edge &= all(earlier_witness(stamps,index[blocked],i,pose,rays,pt) for pt in edge[:,:3])
        if status=='review' and not anchor_ok:status='anchor_incomplete'
        if baseline[i,y,x]!=-1:
            assert baseline[i,y,x]>=99
            status='inflated'
        valid=status=='review'
        flags=[valid and not edge_count,valid and edge_ok,valid and (edge_ok or prior_edge)]
        for j,flag in enumerate(flags):
            if flag:
                assert 0<=cost<=.50 and baseline[i,y,x]==-1
                output[j,i,y,x]=int(math.floor(cost*100+.5))
        rows.append(dict(time=clock(t),frame=i,row=y,col=x,stamp_ns=t,
                 key='|'.join('%s/%s'%v[:2] for v in vs),static_prior=round(cost,5),
                 age_s=round((t-last)*1e-9,4),gap_m=round(dmin,5) if dmin<10 else '',
                 edge_points=edge_count,status=status,strict=int(flags[0]),
                 fresh=int(flags[1]),remembered=int(flags[2])))
    for out in output:
        assert np.array_equal(baseline[baseline>=0],out[baseline>=0])
        assert np.all((out[baseline!=out]>=0)&(out[baseline!=out]<=50))
    # Debounce only reopening. A missing or adverse frame withdraws immediately.
    ok=output[2]!=baseline
    stable=np.zeros_like(ok)
    for i in range(4,len(stamps)):
        if .35 <= (stamps[i]-stamps[i-4])*1e-9 <= .55 and max(np.diff(stamps[i-4:i+1]))<=200000000:
            stable[i]=ok[i-4:i+1].all(axis=0)
    for r in rows:r['stable']=int(stable[r['frame'],r['row'],r['col']])
    output=np.concatenate([output,np.where(stable,output[2],baseline)[None]])
    write(name+'.csv',rows)
    np.savez_compressed(tmp/(name+'_ab.npz'),grids=output,base=baseline,t=stamps)
    print(name,total,len(rows),Counter(r['status'] for r in rows))
    for k in ['strict','fresh','remembered','stable']:
        print(k,Counter((r['col'],r['row']) for r in rows if r[k]))
    return rows

# Sensitivity only. Repeated positive evidence after the last blockage, cancelled
# by a new return within 10 cm of the historical location or a break in continuity.
def earlier_witness(stamps,start,i,pose,rays,pt):
    ident=(start,tuple(pt))
    if ident not in past:past[ident]=[start,False,0]
    state=past[ident]
    for j in range(state[0]+1,i+1):
        s=stamps[j]
        R,o,trusted=pose[s]
        a=(pt-o)@R
        p=rays[s]
        if not trusted or s-stamps[j-1]>200000000 or np.any(np.sum((p[:,:2]-a[:2])**2,axis=1)<=.10**2):
            state[1:]=[False,0]
        elif not state[1]:
            state[2]=state[2]+1 if through(p,a[None,:])[0] else 0
            state[1]=state[2]>=3
        state[0]=j
    return state[1]

if __name__=='__main__':
    for label in ['main','old']:
        past={}
        evaluate(Path(sys.argv[1]),label)
