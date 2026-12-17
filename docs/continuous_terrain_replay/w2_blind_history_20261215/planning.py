"""Paired frozen-pose planner with identical normals, speed, angles and hard layer."""
from review import *
import replay as r
import subprocess
from collections import defaultdict

tmp=Path(sys.argv[1])
data=np.load(tmp/'main_ab.npz')
index={clock(t):i for i,t in enumerate(data['t'])}
labels=['strict','fresh','remembered','stable']
grids=data['grids']
base=data['base']
coords=np.indices((100,100))[::-1].reshape(2,-1).T+.5
frames=list(r.frames())
records=[]
jobs={}
with (tmp/'cases.txt').open('w') as out:
    for j,((goal,stamp,sub,degrees),line) in enumerate(r.lines()):
        idx,s,_,tr,actual,_,_,c,_,_,_,_,step=frames[j//5]
        assert idx==goal and s==stamp
        i=index[r.fmt(stamp)]
        parts=line.split()
        b=11+2*int(parts[10])
        angle=float(parts[2])
        old=(((coords*step-15)@r.rotation(angle).T+c-[tr.translation.x,tr.translation.y])@r.rotation(r.yaw(tr.rotation))+15)/step
        valid=np.all((old>=0)&(old<100),axis=1)
        x,y=np.floor(old[valid]).astype(int).T
        def project(grid):
            a=np.full(10000,-1,int)
            a[valid]=grid[y,x]
            return a
        assert np.array_equal(project(actual),np.array(parts[b:b+10000],int))
        baseline=project(base[i])
        parts[b:b+10000]=map(str,baseline.tolist())
        prefix=' '.join(parts[:-10000])
        jobs[j]=[]
        candidates=[]
        for k in range(len(labels)):
            m=project(grids[k,i])
            assert np.array_equal(m>=99,baseline>=99)
            if np.array_equal(baseline,m):
                jobs[j].append(-1)
                continue
            n=next((n for n,a in enumerate(candidates) if np.array_equal(m,a)),len(candidates))
            if n==len(candidates):candidates.append(m)
            jobs[j].append(n)
        if not candidates:candidates.append(baseline)
        for n,a in enumerate(candidates):
            print(len(labels)*j+n,prefix,*a.tolist(),0,file=out)
        records.append(dict(id=j,goal=goal,time=clock(data['t'][i]),angle=degrees))
assert len(records)==405
args=[sys.argv[2],'--ros-args','--params-file',str(r.CONFIG),'-p','use_sim_time:=true',
      '-r','/local_planning/obstacle_speed_limit:=/offline_memory/unused','--log-level','error']
import os
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='197'
with (tmp/'cases.txt').open() as stdin,(tmp/'solver.log').open('w') as stdout:
    subprocess.run(args,stdin=stdin,stdout=stdout,check=True)
results={}
for line in (tmp/'solver.log').read_text().splitlines():
    p=line.split()
    if p and p[0].isdigit():results[int(p[0]),int(p[1])]=(p[2],np.array(p[3:],float).reshape(-1,3))
for j,row in enumerate(records):
    state,path=results[len(labels)*j,0]
    row['base']=state
    for label,n in zip(labels,jobs[j]):
        s,a=results[len(labels)*j+n,1] if n>=0 else (state,path)
        row[label]=s
        row[label+'_changed']=int(not np.array_equal(a[1:],path[1:]))
        row[label+'_speed_diff']=round(a[0,0]-path[0,0],6) if len(a) and len(path) else ''
        row[label+'_score_diff']=round(a[0,1]-path[0,1],6) if len(a) and len(path) else ''
for label in labels:
    print(label,Counter((r['base'],r[label]) for r in records),sum(r[label+'_changed'] for r in records))
write('planning.csv',records)
