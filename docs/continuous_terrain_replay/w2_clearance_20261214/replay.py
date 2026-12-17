"""Evaluate the logged occupancy and the pre-inflation terrain in an isolated local solver."""
from pathlib import Path
import sys,os,csv,subprocess,math,json
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'w2_field_review_20261214'))
from inputs import read,ts,cases,yaw,wrap,normal_maps,CONFIG,fmt
from local_ab import rotation
from collections import Counter
folder=Path(__file__).resolve().parent
names=['w2','raw','without_front_margin','raw_without_front_margin','symmetric','raw_symmetric','inflated_front10','raw_front30']
def frames():
    d=read('141441')
    tf={ts(tr.header.stamp):tr.transform for _,m in d['/tf'] for tr in m.transforms if tr.child_frame_id=='veh'}
    grids={ts(m.header.stamp):m for _,m in d['/grid_cost_map/local_occupancy_grid_map']}
    normals=normal_maps({ts(m.ndt_pose.header.stamp) for _,m in d['/local_planning/navigation_fallback'] if m.mode==3})
    for idx,(rx,t,xy,v,g) in enumerate(cases(d),1):
        permits=[p for _,p in d['/local_planning/navigation_fallback'] if p.mode==3 and p.goal_stamp==g.header.stamp]
        selected={ts(p.ndt_pose.header.stamp) for p in (permits[0],permits[len(permits)//2],permits[-1])}
        seen=set()
        for p in permits:
            stamp=ts(p.ndt_pose.header.stamp)
            if stamp in seen: continue
            seen.add(stamp)
            m=grids[stamp]
            assert m.info.width==m.info.height==100 and m.info.origin.position.x==m.info.origin.position.y==-15
            assert abs(m.info.resolution-.3)<1e-6
            terrain=normals[stamp]
            raw=np.where(np.isfinite(terrain[-1]),np.floor(terrain[-1]*np.float32(100)+np.float32(.5)),-1).astype(int)
            actual=np.asarray(m.data).reshape(100,100)
            assert np.all(actual[raw>=99]>=99)
            center=np.array([p.ndt_pose.pose.position.x,p.ndt_pose.pose.position.y])
            goal=yaw(p.ndt_pose.pose.orientation)
            yield idx,stamp,stamp in selected,tf[stamp],actual,raw,terrain,center,goal,xy,v,p,m.info.resolution

def lines():
    coords=np.indices((100,100))[::-1].reshape(2,-1).T+.5
    for idx,stamp,sub,tr,actual,raw,terrain,center,goal,xy,v,p,res in frames():
        delta=center-[tr.translation.x,tr.translation.y]
        for residual in (15,10,5,0,-5):
            angle=math.remainder(goal-math.copysign(1,wrap(goal-v[2]))*math.radians(residual),math.tau)
            old=(((coords*res-15)@rotation(angle).T+delta)@rotation(yaw(tr.rotation))+15)/res
            valid=np.all((old>=0)&(old<100),axis=1)
            x,y=np.floor(old[valid]).astype(int).T
            data=np.full((2,10000),-1,int)
            data[0,valid],data[1,valid]=actual[y,x],raw[y,x]
            vec=np.full((3,10000),np.nan)
            vec[:,valid]=terrain[:3,y,x]
            vec[:2]=rotation(yaw(tr.rotation)-angle)@vec[:2]
            header=[*center,angle,0,0,100,100,res,-15,-15,len(xy),*xy.ravel()]
            payload=' '.join('%.8g'%v if math.isfinite(v) else '-3' for v in vec.ravel())
            line=(' '.join(map(str,header))+' '+' '.join(map(str,data[0].tolist()))+' '+
                str(round((ts(p.issued_at)-stamp)*1e9))+' '+payload+' '+' '.join(map(str,data[1].tolist())))
            yield [idx,stamp,int(sub),residual],line

def run(binary,tmp):
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='197'
    args=[binary,'--ros-args','--params-file',str(CONFIG),'-p','use_sim_time:=true','-r','/local_planning/obstacle_speed_limit:=/offline_curve/unused','--log-level','error']
    with (folder/'walls.csv').open('w') as f:
        f.write('pad_cells,gap_cells,shift_cm,regular,slow_sweep,turn180\n')
        f.flush()
        subprocess.run(args,env=dict(os.environ,WALL_TEST='1'),stdout=f,check=True)
    meta=[]
    inp=tmp/'frames.txt'
    with inp.open('w') as f:
        for i,(row,line) in enumerate(lines()):
            meta.append(row)
            f.write(str(i)+' '+line+'\n')
    with inp.open() as f:
        proc=subprocess.run(args,stdin=f,text=True,stdout=subprocess.PIPE,check=True)
    out={}
    for line in proc.stdout.splitlines():
        parts=line.split()
        if parts and parts[0].isdigit():
            ix,variant=map(int,parts[:2])
            out[ix,variant]=[parts[2],np.array(parts[3:],float).reshape(-1,3)]
    assert len(meta)==405 and len(out)==len(names)*len(meta)
    print(Counter((names[k],result) for (i,k),(result,_) in out.items()))
    np.savez_compressed(tmp/'paths.npz',meta=meta,
        status=[out[i,k][0] for i in range(len(meta)) for k in range(len(names))],
        **{'p%d_%d'%(i,k):a for (i,k),(r,a) in out.items() if len(a)})
if __name__=='__main__':run(sys.argv[1],Path(sys.argv[2]))
