"""Frozen-scene handoff sensitivity test, no control commands."""
from inputs import *
import subprocess, csv, os
from collections import Counter
def rotation(a):
    c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s],[s,c]])

def project(m,tr,pivot,angle,normals):
    i=m.info
    assert i.width==i.height==100 and m.header.frame_id=='veh'
    origin=np.array([i.origin.position.x,i.origin.position.y])
    coords=(np.indices((100,100))[::-1].reshape(2,-1).T+.5)*i.resolution+origin
    delta=pivot-[tr.translation.x,tr.translation.y]
    xy=(coords@rotation(angle).T+delta)@rotation(yaw(tr.rotation))
    valid=np.all((xy>=origin)&(xy<origin+100*i.resolution),axis=1)
    x,y=np.floor((xy[valid]-origin)/i.resolution).astype(int).T
    values=np.full(10000,-1,int)
    values[valid]=np.array(m.data)[y*100+x]
    left_rear=np.zeros(10000,bool)
    old=(np.c_[x,y]+.5)*i.resolution+origin
    left_rear[valid]=(old[:,0]<0)&(old[:,1]>0)&(np.linalg.norm(old,axis=1)<=2.5)
    vec=np.full((3,10000),np.nan)
    vec[:,valid]=normals[:3,y,x]
    vec[:2]=rotation(yaw(tr.rotation)-angle)@vec[:2]
    payload=' '.join('%.8g'%v if math.isfinite(v) else '-3' for v in vec.ravel())
    raw=np.zeros(10000,bool)
    raw[valid]=normals[-1,y,x]>=.99
    return values,left_rear,payload,raw

def run(binary):
    assert os.getenv('ROS_DOMAIN_ID')=='197' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
    d=read('141441')
    tf={ts(tr.header.stamp):tr.transform for _,m in d['/tf'] for tr in m.transforms if tr.child_frame_id=='veh'}
    grids={ts(m.header.stamp):m for _,m in d['/grid_cost_map/local_occupancy_grid_map']}
    normals=normal_maps({ts(m.ndt_pose.header.stamp) for _,m in d['/local_planning/navigation_fallback'] if m.mode==3})
    rows=[]; lines=[]
    for idx,(rx,t,xy,v,g) in enumerate(cases(d),1):
        permits=[p for _,p in d['/local_planning/navigation_fallback'] if p.mode==3 and p.goal_stamp==g.header.stamp]
        for label,p in [('first',permits[0]),('middle',permits[len(permits)//2]),('last',permits[-1])]:
            ref=p.ndt_pose
            stamp=ts(ref.header.stamp)
            m=grids[stamp]; info=m.info
            center=np.array([ref.pose.position.x,ref.pose.position.y])
            goal=yaw(ref.pose.orientation)
            for residual in [15,10,5,0,-5]:
                angle=math.remainder(goal-math.copysign(1,wrap(goal-v[2]))*math.radians(residual),math.tau)
                costs,lr,payload,raw=project(m,tf[stamp],center,angle,normals[stamp])
                variants={'scene':costs,'free':np.zeros_like(costs),'without_lr':np.where(lr & (costs>=99),0,costs),
                          'keep_lr_before_inflation':np.where(lr & (costs>=99) & ~raw,0,costs),
                          'only_lr':np.where(lr & (costs>=99),100,0),
                          'hard_only':np.where(costs>=99,100,0),'unknown_only':np.where(costs<0,-1,0)}
                for name,grid in variants.items():
                    rows.append(dict(goal=idx,when=label,stamp=fmt(stamp),residual=residual,map=name))
                    rec=[len(rows),*center,angle,0,0,100,100,info.resolution,info.origin.position.x,info.origin.position.y,len(xy),*xy.ravel(),*grid]
                    lines.append(' '.join(map(str,rec))+' '+str(round((ts(p.issued_at)-stamp)*1e9))+' '+payload)
    proc=subprocess.run([binary,'--ros-args','--params-file',str(CONFIG),'-p','use_sim_time:=true','-r','/local_planning/obstacle_speed_limit:=/offline_curve/unused','--log-level','error'],input='\n'.join(lines)+'\n',text=True,capture_output=True)
    if proc.returncode:raise RuntimeError((proc.stderr[-600:],proc.stdout[-300:]))
    for line in proc.stdout.splitlines():
        vals=line.split()
        if not vals or not vals[0].isdigit():continue
        item=rows[int(vals[0])-1]
        item['result']=vals[1] if len(vals)==2 else ('normal' if vals[1]=='1' else 'slow' if vals[10]=='1' else 'failed')
        if len(vals)>2:
            assert len(vals)==17 and ((vals[9]=='1')==(item['result'] in ['normal','slow']))
            item.update(off_ok=int(vals[1]),on_ok=int(vals[9]),on_slow=int(vals[10]))
            assert vals[2]=='0' and (vals[1]=='0' or vals[10]=='0')
            item.update(zip(['k','v','w','alpha','length'],map(float,vals[11:16])))
    assert all('result' in r for r in rows)
    with Path(__file__).with_name('local.csv').open('w') as f:
        w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader();w.writerows(rows)
    for name in variants:
        print(name,Counter(r['result'] for r in rows if r['map']==name))
    for i in range(1,7):
        print(i,[(r['residual'],r['result'],round(r.get('alpha',0),3)) for r in rows if r['map']=='scene' and r['when']=='first' and r['goal']==i])
if __name__=='__main__':run(sys.argv[1])
