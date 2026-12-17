"""Generate goal-level diagnostics. Run under the W2 environment from workspace root."""
from inputs import *
import json,csv
from collections import Counter
from local_ab import rotation
out=Path(__file__).resolve().parent
base=Path(sys.argv[1])
d=read('141441')
paths=list(cases(d));gs=maps()
tf={ts(tr.header.stamp):tr.transform for _,m in d['/tf'] for tr in m.transforms if tr.child_frame_id=='veh'}
grids={ts(m.header.stamp):m for _,m in d['/grid_cost_map/local_occupancy_grid_map']}
normals=normal_maps({ts(m.ndt_pose.header.stamp) for _,m in d['/local_planning/navigation_fallback'] if m.mode==3})
def direct(grid,xy,gm):
    # Test the original global centerline against timestamp-matched unrotated local cells.
    tr=tf[ts(grid.header.stamp)]
    world0=[tr.translation.x,tr.translation.y]
    r=grid.info.resolution
    y,x=np.where(np.array(grid.data).reshape(100,100)>=99)
    centers=(np.c_[x,y]+.5)*r-15.
    mask=(centers[:,0]<0)&(centers[:,1]>0)&(np.linalg.norm(centers,axis=1)<=2.5)
    lr=centers[mask]
    count,lo,hi,terr=normals[ts(grid.header.stamp)][3:,y[mask],x[mask]]
    assert not np.any((terr>=.985)&(terr<.99))
    raw=terr>=.99
    evidence=raw & (count>=2) & ((hi-lo)>=.15)
    near_raw=float(np.min(np.linalg.norm(lr[raw],axis=1))) if raw.any() else None
    pos=lr@rotation(yaw(tr.rotation)).T+world0
    i=gm.info
    col,row=np.floor((pos-[i.origin.position.x,i.origin.position.y])/i.resolution).astype(int).T
    costs=np.array(gm.data).reshape(i.height,i.width)[row,col]
    pts=(xy-world0)@rotation(yaw(tr.rotation))
    a=np.diff(pts,axis=0)
    s=np.r_[0,np.cumsum(np.linalg.norm(a,axis=1))]
    steps=np.arange(0,3.001,.01)
    p=np.array([np.interp(steps,s,c) for c in pts.T]).T
    heading=a[np.searchsorted(s,steps,side='right')-1]
    unit=heading/np.linalg.norm(heading,axis=1)[:,None]
    circles=p[:,None,:]+np.array([-.12,0,.325])[None,:,None]*unit[:,None,:]
    hit=None
    if len(lr):
        distances=np.maximum(np.abs(circles[:,:,None,:]-lr)-r/2,0)
        touched=np.flatnonzero((distances**2).sum(axis=3).min(axis=(1,2))<=.3**2)
        if len(touched):hit=float(steps[touched[0]])
    return dict(raw=int(raw.sum()),with_points=int(evidence.sum()),max_height_span=float(np.max((hi-lo)[evidence])) if evidence.any() else None,near_raw=near_raw,lr_hard=len(lr),global_hard=int((costs>=99).sum()),global_unknown=int((costs<0).sum()),hit_s=hit,
                nearest_m=float(min(np.linalg.norm(lr,axis=1))) if len(lr) else None)
def omega(topic,f,a,b):
    q=[(t,f(m)) for t,m in subset(d[topic],a,b+.7)]
    return dict(peak=max(abs(x) for t,x in q),delay=next((t-a for t,x in q if abs(x)>.05),None),
                area_deg=math.degrees(sum(x*(t2-t) for (t,x),(t2,_) in zip(q,q[1:]))))
def stats(x):
    return dict(n=len(x),p50=np.median(x),p95=np.percentile(x,95),max=max(x))
local=list(csv.DictReader((out/'local.csv').open()))
by_variant={n:[r['result'] for r in local if r['map']==n] for n in sorted({r['map'] for r in local})}
summary={k:Counter(v) for k,v in by_variant.items()}
alpha=[float(r['alpha']) for r in local if r['map']=='scene' and r['result']=='normal']
summary.update(alpha=stats(alpha),over_030=sum(a>.30 for a in alpha),
    same_as_only_lr=by_variant['scene']==by_variant['only_lr'],same_as_hard=by_variant['scene']==by_variant['hard_only'])
trials={tag:json.loads((base/tag/'node_paths.json').read_text()) for tag in ('none','corridor','soft','both','static_both')}
rows=[]
for i,(rx,t,xy,v,g) in enumerate(paths):
    seq=[(ts(p.issued_at),p) for _,p in d['/local_planning/navigation_fallback'] if p.goal_stamp==g.header.stamp]
    permits=[(t,p) for t,p in seq if p.mode==3]
    a,p=permits[0]; b=min(t for t,p in seq if t>permits[-1][0])
    end=paths[i+1][0] if i+1<len(paths) else d['/cmd_vel'][-1][0]
    err=wrap(yaw(p.ndt_pose.pose.orientation)-yaw(last(d['/tf'],a)[1].transforms[0].transform.rotation))
    delta=np.diff(xy,axis=0); lengths=np.linalg.norm(delta,axis=1)
    k=2*abs(np.cross(delta[:-1],delta[1:]))/(lengths[:-1]*lengths[1:]*np.linalg.norm(delta[:-1]+delta[1:],axis=1))
    gm=last(gs,rx)[1]
    samples=[direct(grids[ts(m.ndt_pose.header.stamp)],xy,gm) for _,m in permits]
    direct_hits=[r['hit_s'] for r in samples if r['hit_s'] is not None]
    compare={}
    for tag,replay in trials.items():
        test=np.asarray(replay[i]['xy'])
        compare[tag]=dict(points=len(test),max_xy_diff=float(max(np.linalg.norm(test-xy,axis=1))) if test.shape==xy.shape else None)
    rows.append(dict(goal=i+1,time=fmt(rx),latency_ms=(t-rx)*1000,changed_cells=int(np.count_nonzero(np.asarray(gm.data)!=gs[0][1].data)),
        path_len=sum(lengths),detour=sum(lengths)/np.linalg.norm(xy[-1]-xy[0]),k=max(k),start_error=err,
        heading_change_4m=wrap(math.atan2(*delta[np.searchsorted(np.cumsum(lengths),4),::-1])-math.atan2(*delta[0,::-1])),
        permit_s=b-a,ideal_s=math.radians(abs(err)-15)/.18,available_s=end-a,
        cmd=omega('/cmd_vel',lambda m:m.angular.z,a,b),wheel=omega('/chassis/measured_twist',lambda m:m.twist.angular.z,a,b),
        odom=omega('/odom_by_imu_gnss',lambda m:m.twist.twist.angular.z,a,b),
        wheel_v=max(abs(m.twist.linear.x) for t,m in subset(d['/chassis/measured_twist'],a,b+.7)),
        n=len(samples),hits=len(direct_hits),hit_min=min(direct_hits,default=None),hit_max=max(direct_hits,default=None),
        unique_grids=len(set(ts(m.ndt_pose.header.stamp) for _,m in permits)),
        current_evidence=sum(x['with_points']>0 for x in samples),
        with_global_hard=sum(x['global_hard']>0 for x in samples),
        first=samples[0],replay=compare,local=Counter(r['result'] for r in local if r['map']=='scene' and int(r['goal'])==i+1)))
ticks=[json.loads(m.data) for t,m in d['/local_planning/input_timing'] if paths[0][0]<=t]
ages={}
for topic,threshold in [('/grid_cost_map/local_occupancy_grid_map',350),('/ndt_out/ndt_pose',350),('/chassis/measured_twist',250)]:
    ages_ms=[]
    for r in ticks:
        t=r['stamp_ns']/1e9
        ages_ms.append((t-ts(last(d[topic],t)[1].header.stamp))*1000)
    ages[topic]={**stats(ages_ms),'over':sum(t>threshold for t in ages_ms)}
odom={m.header.stamp.sec*10**9+m.header.stamp.nanosec:m.twist.twist for t,m in d['/odom_by_imu_gnss']}
pairs=[(odom[r['odom_last_stamp_ns']],last(d['/chassis/measured_twist'],r['stamp_ns']/1e9)[1].twist) for r in ticks if r['odom_last_stamp_ns'] in odom]
risk=[(m,w) for m,w in pairs if m.linear.x>=.05 and abs(w.linear.x)<=.03]
data=dict(goals=rows,local=summary,ages_ms=ages,odom=dict(n=len(pairs),over_005=len(risk),wheel_still=sum(abs(w.angular.z)<=.05 for m,w in risk),
    clipped=sum(abs(m.angular.z/m.linear.x)>2 for m,w in risk)),chassis_states=Counter(json.loads(m.data)['state'] for t,m in d['/chassis/state'] if t>=paths[0][0]))
(out/'results.json').write_text(json.dumps(data,indent=2,default=float)+'\n')
for r in rows:print(r['goal'],*(round(r[k],3) if r[k]!=None else '-' for k in 'start_error detour heading_change_4m ideal_s available_s n hits hit_min hit_max'.split()),r['first'])
print(summary,ages,data['odom'],data['chassis_states'])
