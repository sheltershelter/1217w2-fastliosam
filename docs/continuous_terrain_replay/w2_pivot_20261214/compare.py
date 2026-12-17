"""Run from ros2_ws. Recompute the two sweep decisions only, on recorded poses."""
import sys, csv, math, tempfile, subprocess
from pathlib import Path
from collections import Counter
here=Path(__file__).resolve().parent
old=here.parent/'w2_141441_20261214'
sys.path.insert(0,str(old))
from analyze import read,ts,yaw,last
d=read('141441')
tf=[(t,v) for t,m in d['/tf'] for v in m.transforms if v.child_frame_id=='veh']
grids=d['/grid_cost_map/local_occupancy_grid_map']
inputs=[]
cases=[]
for i,(_,g) in enumerate(d['/move_base_simple/goal'],1):
    modes=[(ts(m.issued_at),m) for _,m in d['/local_planning/navigation_fallback'] if m.goal_stamp==g.header.stamp]
    turns=[(t,m) for t,m in modes if m.mode==3]
    end=next(t for t,m in modes if t>turns[-1][0])
    pivot=turns[0][1].ndt_pose.pose
    for t,mode in turns+[(end,None)]:
        grid=next(m for _,m in grids if m.header.stamp==mode.ndt_pose.header.stamp) if mode else last(grids,t)[1]
        ref=next(v.transform for _,v in tf if v.header.stamp==grid.header.stamp)
        veh=last(tf,t)[1].transform
        ga=yaw(ref.rotation)
        def project(p):
            x,y=p.x-ref.translation.x,p.y-ref.translation.y
            return [math.cos(ga)*x+math.sin(ga)*y,-math.sin(ga)*x+math.cos(ga)*y]
        a=yaw(veh.rotation)
        assert grid.info.width==grid.info.height==100
        origin=grid.info.origin.position
        args=project(pivot.position)+project(veh.translation)+[math.remainder(a-ga,math.tau),
              math.remainder(yaw(pivot.orientation)-a,math.tau),origin.x,origin.y,grid.info.resolution]
        inputs.append(' '.join(map(str,args+list(grid.data))))
        cases.append([i,round(t-turns[0][0],3),int(mode is not None)])
with tempfile.TemporaryDirectory() as tmp:
    exe=tmp+'/compare'
    subprocess.run(['g++','-std=c++17','-O2','-Isrc/planning/local_planning/include',str(here/'compare.cpp'),'-o',exe],check=True)
    results=subprocess.run([exe],input='\n'.join(inputs)+'\n',text=True,capture_output=True,check=True).stdout.splitlines()
assert len(results)==len(cases)==95
for r,v in zip(cases,results):
    r.extend(map(int,v.split()))
    assert r[2]==r[3]
print(Counter(tuple(r[2:]) for r in cases))
with (here/'sweeps.csv').open('w') as out:
    writer=csv.writer(out)
    writer.writerow(['goal','seconds','recorded_permit','clear_005','clear_050'])
    writer.writerows(cases)
