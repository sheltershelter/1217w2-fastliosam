"""Open loop, independent Frenet solves. No controller and no bag publishers."""
import sys
import json
import subprocess
from pathlib import Path
from bisect import bisect_right
from collections import Counter
import numpy as np
from tf2_ros import Buffer, TransformException
from rclpy.time import Time
from rclpy.duration import Duration

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent/'w2_alignment_20261211'))
from compare_turn_sweeps import Bag, ns, yaw

def frames(path, skips):
    bag=Bag(path)
    tf=Buffer(cache_time=Duration(seconds=600))
    for topic,put in [('/tf_static',tf.set_transform_static),('/tf',tf.set_transform)]:
        for _,m in bag.read(topic):
            for t in m.transforms:
                put(t,'bag')
    routes=[(rx,m) for rx,m in bag.read('/global_planning/path')]
    odom=sorted([(ns(m.header.stamp),m.twist.twist.linear.x,m.twist.twist.angular.z)
                 for _,m in bag.read('/odom_by_imu_gnss')])
    for rx,grid in bag.read('/grid_cost_map/local_occupancy_grid_map'):
        st=ns(grid.header.stamp)
        i=bisect_right(routes,st,key=lambda x:x[0])-1
        if i<0 or len(routes[i][1].poses)<3:
            skips['no_path']+=1
            continue
        j=bisect_right(odom,st,key=lambda x:x[0])-1
        if j<0 or st-odom[j][0]>100000000:
            skips['no_recent_odom']+=1
            continue
        try:
            t=tf.lookup_transform('map','veh',Time(nanoseconds=st)).transform
        except TransformException:
            skips['no_tf']+=1
            continue
        route=routes[i][1]
        assert grid.header.frame_id=='veh' and route.header.frame_id=='map'
        points=[]
        for p in route.poses:
            pair=(p.pose.position.x,p.pose.position.y)
            if not points or np.hypot(pair[0]-points[-1][0],pair[1]-points[-1][1])>1e-4:
                points.append(pair)
        if len(points)<3:
            skips['short_route']+=1
            continue
        yield (bag.rel(st), t.translation.x,t.translation.y,yaw(t.rotation),*odom[j][1:],
               grid.info.width,grid.info.height,grid.info.resolution, grid.info.origin.position.x,
               grid.info.origin.position.y,len(points),*np.ravel(points),*grid.data)

def obstacles():
    points=[(float(x),0.) for x in np.arange(-1,10.01,.25)]
    # Symmetric bars on the centerline, then an impassable wall.
    for u in (0.,.4):
        for half in (1,2,3,40):
            for col in range(54,65):
                grid=np.zeros((100,100),dtype=int)
                grid[50-half:50+half,col]=100
                yield (col+100*half+int(u*1e5),0,0,0,u,0,100,100,.3,-15,-15,
                       len(points),*np.ravel(points),*grid.ravel().tolist())

def synthetic():
    # Cross-track recovery on open ground. No imposed changes to recorded input.
    idx=0
    for heading in (0,.15,.3,.45,.55,-.3,-.55):
        for y in (0,.3,.6,1.,1.5,2.,2.5,3.,3.5):
            for length in (4.,6.,10.):
                points=[(float(x),0.) for x in np.arange(-1,length+.01,.25)]
                idx+=1
                yield (idx,0,y,heading,0,0,100,100,.3,-15,-15,
                       len(points),*np.ravel(points),*([0]*10000))

def run(w,path,kind='open',generate=synthetic):
    name=path.stem if path else kind
    f=w/(name+'.in')
    skips=Counter()
    if not path or not f.exists() or f.stat().st_mtime < max(path.stat().st_mtime,Path(__file__).stat().st_mtime):
        n=0
        with f.open('w') as out:
            for row in (frames(path,skips) if path else generate()):
                print(*row,file=out)
                n+=1
        f.with_suffix('.counts').write_text(json.dumps([n,skips]))
    n,skips=json.loads(f.with_suffix('.counts').read_text())
    cmd=[str(w/'build/local_planning/curve_replay'),'--ros-args','--params-file',
         str(here.parents[2]/'src/common/config/scout_mini_continuous_trial.yaml'),
         '--params-file',str(here.parents[2]/'src/common/config/scout_mini_curvature_trial.yaml'),
         '-p','use_sim_time:=true',
         '-r','/local_planning/obstacle_speed_limit:=/offline_curve/unused','--log-level','error']
    results=w/(name+'.out')
    with f.open() as inp, results.open('w') as out:
        subprocess.run(cmd,stdin=inp,stdout=out,check=True)
    lines=[line.split() for line in results.read_text().splitlines()]
    assert n==len(lines) and all(len(line) in (2,17) for line in lines), (n,len(lines),lines[:2])
    skips.update(Counter(line[1] for line in lines if len(line)==2))
    a=np.array([line for line in lines if len(line)==17],dtype=float)
    report=dict(source=str(path or kind), paired=n, skipped=skips, evaluated=len(a))
    if len(a):
        old,new=a[:,1:9],a[:,9:]
        normal=old[:,0]>0
        gained=(~normal)&(new[:,0]>0)
        assert np.array_equal(old[normal,:7],new[normal,:7])
        assert np.all(new[gained,1]==1)
        if kind=='bars':
            assert not np.any(gained & (a[:,0]>4000)), "wall or fast recovery"
            assert not np.any(new[(a[:,0]%40000)>4000,0]), "wall crossing"
        report.update(baseline=int(normal.sum()),candidate=int(new[:,0].sum()),
                      recovered=int(gained.sum()),unchanged_failures=int((new[:,0]==0).sum()),
                      timing_ms_p50_p95_p99=[np.round(np.percentile(x[:,7],[50,95,99]),3).tolist() for x in (old,new)],
                      recovery_peak_k_speed_yaw_accel=np.round(new[gained,2:6].max(axis=0),6).tolist() if gained.any() else [],
                      recovered_stamps_or_ids=a[gained,0].tolist())
    if path:
        # Diagnostic counterfactual only. Keep pose, twist and route fixed for
        # baseline failures, remove map costs solely in this extra offline pass.
        failed=w/(name+'.failed')
        with failed.open('w') as out, f.open() as inp:
            for row,line in zip(inp,lines,strict=True):
                if len(line)==17 and line[1]=='0':
                    head=row.split()
                    print(*head[:-10000],*([0]*10000),file=out)
        with failed.open() as inp:
            control=subprocess.run(cmd,stdin=inp,stdout=subprocess.PIPE,check=True,text=True)
        trials=[line.split() for line in control.stdout.splitlines()]
        assert all(len(x)==17 for x in trials)
        report['zero_cost_control_on_baseline_failures']={
            'total':len(trials),'baseline':sum(x[1]=='1' for x in trials),
            'candidate':sum(x[9]=='1' for x in trials)}
    print(name,report,flush=True)
    return report

if __name__=='__main__':
    w=Path(sys.argv[1])
    records=[run(w,Path(p)) for p in sys.argv[2:]]
    records.extend([run(w,None),run(w,None,"bars",obstacles)])
    (w/'local.json').write_text(json.dumps(records,indent=2)+'\n')
