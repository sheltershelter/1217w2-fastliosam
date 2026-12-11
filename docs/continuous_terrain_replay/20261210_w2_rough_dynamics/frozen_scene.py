"""Replay one frozen W2 scene with and without observed roll/pitch oscillation."""
import json
import os
from pathlib import Path
import sqlite3
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,PointCloud2,PointField
from std_msgs.msg import Header
from rclpy.serialization import deserialize_message
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from replay_labels import ROOT,FAST,GROUND,W2,OBSTACLE,MOTION,as_xyz,launch,ns


def recorded_roll_pitch(run):
    bag=ROOT/'bags'/f'mapping_2026-12-10_{run}'
    all_imu=[]
    for p in sorted(bag.glob('*.db3')):
        with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True) as db:
            for (b,) in db.execute("SELECT data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/imu/raw_data' ORDER BY m.timestamp"):
                m=deserialize_message(b,Imu)
                q=m.orientation
                a=m.linear_acceleration
                all_imu.append([ns(m),q.x,q.y,q.z,q.w,a.x,a.y,a.z])
    a=np.array(all_imu)
    ref=json.loads((FAST.parent/'report.json').read_text())
    previous=next(r for r in ref['runs'] if r['run']==run)
    import yaml
    m=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    t0=m['starting_time']['nanoseconds_since_epoch']
    elapsed=(a[:,0]-t0)*1e-9
    def window(w):
        start=w['elapsed_s']-1.
        stop=start+4.
        mask=(elapsed>=start)&(elapsed<=stop)
        if mask.sum()<350 or np.diff(elapsed[mask]).max()>.025:
            return None
        rp=Rotation.from_quat(a[mask,1:5]).as_euler('xyz')[:,:2]
        x=rp-gaussian_filter1d(rp,25,axis=0)
        f=elapsed[mask]
        t=np.arange(start+.10,stop-.05,.10)
        sample=np.column_stack([np.interp(t,f,x[:,j]) for j in range(2)])
        return sample,start,w['clock']
    candidates=[v for x in previous['rough_windows'] if (v:=window(x)) is not None]
    trace,start,reported=max(candidates,key=lambda v:np.linalg.norm(v[0],axis=1).max())
    return trace,t0+round((start+2)*1e9),reported


def cloud(points,stamp):
    sec,nsec=divmod(stamp,10**9)
    xyzi=np.ones((len(points),4),dtype='<f4')
    xyzi[:,:3]=points
    fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z','intensity'))]
    return PointCloud2(header=Header(stamp=Time(sec=sec,nanosec=nsec),frame_id='veh'),
                       width=len(points),height=1,is_dense=True,point_step=16,row_step=xyzi.nbytes,
                       fields=fields,data=xyzi.tobytes())


def trial(run,base,prior):
    scene=prior/run
    trace,stamp,window=recorded_roll_pitch(run)
    idx=np.load(scene/'index.npy')
    k=np.argmin(abs(idx[:,0]-stamp))
    _,s_off,count,_,g_count,_=idx[k]
    frame=np.memmap(scene/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)[s_off:s_off+count]
    ground=np.array(frame[:g_count])
    obs=np.array(frame[g_count:])
    obs=obs[np.linalg.norm(obs[:,:2],axis=1)<20.]
    ground=ground[np.linalg.norm(ground[:,:2],axis=1)<20.]
    assert len(ground)>500 and len(obs)>5000
    os.environ['ROS_LOG_DIR']=str(base/'ros_logs')
    rclpy.init()
    node=rclpy.create_node('frozen_scene_replay')
    odom=node.create_publisher(Odometry,MOTION,4)
    gpub=node.create_publisher(PointCloud2,GROUND,4)
    opub=node.create_publisher(PointCloud2,OBSTACLE,4)
    received={}
    sub=node.create_subscription(PointCloud2,W2,lambda m:received.__setitem__(ns(m),as_xyz(m)),10)
    def wait(pred,max_wait):
        until=time.monotonic()+max_wait
        while not pred() and time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.01)
        assert pred(),'W2 offline synchronization timeout'
    try:
        with launch(base,'dynamic','dynamic_filter.launch.py','filter_ground_in_dynamic_cells:=true',
                    'dynamic_ground_dilation_cells:=1'):
            wait(lambda:(min(p.get_subscription_count() for p in (odom,gpub,opub))>0 and
                         node.count_publishers(W2)>0),15.)
            motion=Odometry(header=Header(frame_id='odom'),child_frame_id='veh')
            motion.pose.pose.orientation.w=1.
            reports=[]
            counter=0
            phases=[('warm',np.zeros((65,2))),('fixed',np.zeros((len(trace),2))),
                    ('tilt',trace),('recovery',np.zeros((20,2)))]
            for name,angles in phases:
                rows=[]
                for roll,pitch in angles:
                    when=1_700_000_000_000_000_000+counter*100_000_000
                    counter+=1
                    sec,nsec=divmod(when,10**9)
                    motion.header.stamp=Time(sec=sec,nanosec=nsec)
                    inverse=Rotation.from_euler('xyz',[roll,pitch,0.]).inv()
                    g=inverse.apply(ground).astype('<f4'); o=inverse.apply(obs).astype('<f4')
                    odom.publish(motion)
                    opub.publish(cloud(o,when))
                    gpub.publish(cloud(g,when))
                    wait(lambda:when in received,1.)
                    output=received.pop(when)
                    match=cKDTree(g).query(output[:len(g)],distance_upper_bound=.0001)[0]
                    retained=int(np.isfinite(match).sum())
                    rejected_ground=len(g)-retained
                    rejected_obstacles=len(o)-(len(output)-retained)
                    assert 0<=rejected_obstacles<=len(o) and 0<=rejected_ground<=len(g)
                    rows.append([float(np.rad2deg(roll)),float(np.rad2deg(pitch)),
                                 rejected_ground,rejected_obstacles])
                if name!='warm':
                    a=np.array(rows)
                    reports.append({'phase':name,'frames':len(a),'max_roll_deg':float(abs(a[:,0]).max()),
                                    'max_pitch_deg':float(abs(a[:,1]).max()),
                                    'ground_removed_median_pct':100*float(np.median(a[:,2]))/len(ground),
                                    'ground_removed_p95_pct':100*float(np.percentile(a[:,2],95))/len(ground),
                                    'nonground_dynamic_median_pct':100*float(np.median(a[:,3]))/len(obs),
                                    'nonground_dynamic_p95_pct':100*float(np.percentile(a[:,3],95))/len(obs),
                                    'by_frame':rows})
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    res={'run':run,'frozen_scene_header_ns':int(idx[k,0]),'recorded_attitude_window':window,
         'ground_points':len(ground),'non_ground_points':len(obs),
         'control':'Freeze the same spatial points and pose. Compare identical repeated observations to the same points expressed through measured high-pass roll/pitch at 10 Hz. Classifier inputs directly to W2; no reclassification by the ground segmentation frontend. All scene points stationary by construction.',
         'results':reports}
    (base/'frozen.json').write_text(json.dumps(res,ensure_ascii=False,indent=2)+'\n')
    for x in reports:
        print(run,{k:v for k,v in x.items() if k!='by_frame'},flush=True)


if __name__=='__main__':
    trial(sys.argv[1],Path(sys.argv[2]),Path(sys.argv[3]))
