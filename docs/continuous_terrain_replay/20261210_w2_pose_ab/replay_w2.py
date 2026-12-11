"""Regenerate W2 with one common lidar stream and recorded INS-based motion."""
from collections import Counter
from contextlib import contextmanager, ExitStack
from pathlib import Path
import json
import os
import signal
import sqlite3
import subprocess
import sys
import time

import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


ROOT=Path('/home/shelter/ros2_ws')
FAST=ROOT/'docs/continuous_terrain_replay/20261210_xyzirt_fastlio/replay_data'
LIDAR='/rslidar_points_fairy'
MOTION='/odom_by_imu_gnss'
GROUND='/all_lidars_preprocessed_ground_ros'
W2='/static_point_ros'
MAX_MATCH_NS=15_000_000


def ns(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def read(folder, topic, kind):
    paths=sorted(folder.glob('*.db3'),key=lambda p:int(p.stem.rsplit('_',1)[-1]))
    for p in paths:
        with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True) as db:
            ids=db.execute('SELECT id FROM topics WHERE name=?',(topic,)).fetchone()
            if ids is not None:
                for (data,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',ids):
                    yield deserialize_message(data,kind)


def as_xyz(cloud):
    assert not cloud.is_bigendian and cloud.header.frame_id=='veh'
    f={field.name:field for field in cloud.fields}
    assert all(f[k].datatype==7 for k in 'xyz')
    dtype=np.dtype({'names':list('xyz'),'formats':['<f4']*3,
                    'offsets':[f[k].offset for k in 'xyz'],'itemsize':cloud.point_step})
    a=np.ndarray((cloud.height,cloud.width),dtype,buffer=cloud.data,
                 strides=(cloud.row_step,cloud.point_step))
    points=np.column_stack([a[k].ravel() for k in 'xyz'])
    return points[np.isfinite(points).all(axis=1)]


@contextmanager
def launch(directory,tag,launch_name,*args):
    with (directory/f'{tag}.log').open('w') as log:
        child=subprocess.Popen(['ros2','launch','lidar_preprocess',launch_name,*args],
                               stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,
                               start_new_session=True,cwd=directory)
        try:
            yield child
        finally:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:
                    child.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGTERM)
                    child.wait(6)


def run():
    rid,base=sys.argv[1:]
    work=Path(base)
    folder=ROOT/'bags'/f'mapping_2026-12-10_{rid}'
    shot_ns=set(np.load(FAST/rid/'scan_times.npy')[:,0].tolist())
    motion=list(read(folder,MOTION,Odometry))
    times=np.array([ns(m) for m in motion],dtype=np.int64)
    assert np.all(np.diff(times)>0)
    transforms={}
    for msg in read(folder,'/tf_static',TFMessage):
        for t in msg.transforms:
            transforms[t.header.frame_id,t.child_frame_id]=t
    assert ('veh','rslidar_link') in transforms
    os.environ['ROS_LOG_DIR']=str(work/'ros_logs')
    rclpy.init()
    node=rclpy.create_node('offline_w2_observer')
    lidar_pub=node.create_publisher(PointCloud2,LIDAR,5)
    odom_pub=node.create_publisher(Odometry,MOTION,10)
    tf_pub=node.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cache={GROUND:{},W2:{}}
    def capture(msg,topic):
        cache[topic][ns(msg)]=as_xyz(msg)
    subscriptions=[node.create_subscription(PointCloud2,topic,lambda m,t=topic:capture(m,t),10)
                   for topic in (GROUND,W2)]
    counts=Counter()
    output=[]
    def spin_until(predicate, deadline):
        while not predicate() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
        return bool(predicate())
    try:
        with ExitStack() as stack, (work/'static.xyz').open('wb') as static_out, (work/'ground.xyz').open('wb') as ground_out:
            preprocess=stack.enter_context(launch(work,'preprocess','single_lidar_preprocess.launch.py',
                                  'use_autoware_scan_ground_filter:=true','ground_voxel_leaf_size:=0.22'))
            dynamics=stack.enter_context(launch(work,'dynamic','dynamic_filter.launch.py',
                                  'filter_ground_in_dynamic_cells:=true','dynamic_ground_dilation_cells:=1'))
            ready=lambda:(lidar_pub.get_subscription_count()>0 and odom_pub.get_subscription_count()>0 and
                          node.count_publishers(GROUND)>0 and node.count_publishers(W2)>0)
            if not spin_until(ready,time.monotonic()+20):
                raise RuntimeError('W2 send/receive endpoints did not start')
            tf_pub.publish(TFMessage(transforms=list(transforms.values())))
            spin_until(lambda:False,time.monotonic()+.35)
            s_offset=0
            g_offset=0
            for lidar in read(folder,LIDAR,PointCloud2):
                assert preprocess.poll() is None and dynamics.poll() is None
                stamp=ns(lidar)
                counts['raw_lidar']+=1
                if stamp not in shot_ns:
                    counts['ineligible_in_FAST_replay']+=1
                    continue
                k=int(np.clip(np.searchsorted(times,stamp),1,len(times)-1))
                k=min((k-1,k),key=lambda k:abs(int(times[k])-stamp))
                dt=int(times[k])-stamp
                if abs(dt)>MAX_MATCH_NS:
                    counts['no_recorded_motion_near_scan']+=1
                    continue
                assert (motion[k].header.frame_id,motion[k].child_frame_id)==('odom','veh')
                reference=stamp//1000*1000
                sec,nsec=divmod(reference,10**9)
                # Keep the original INS pose and deterministic nearest-stamp pairing.
                # An exact header suppresses ApproximateTime's variable lookahead.
                motion[k].header.stamp=Time(sec=sec,nanosec=nsec)
                odom_pub.publish(motion[k])
                lidar_pub.publish(lidar)
                counts['published']+=1
                condition=lambda:all(reference in cache[t] for t in (GROUND,W2))
                if not spin_until(condition,time.monotonic()+1.0):
                    raise RuntimeError(f'{rid}: no full W2 output for {stamp}, cache timestamps {[(t,list(v)[-4:]) for t,v in cache.items()]}')
                stat=cache[W2].pop(reference)
                cand=cache[GROUND].pop(reference)
                # W2 prepends precisely the ground returns retained by its
                # dynamic-neighborhood guard. Verify it using measured coordinates.
                limit=min(len(cand),len(stat))
                dist=cKDTree(cand).query(stat[:limit],distance_upper_bound=.0001)[0]
                hits=np.isfinite(dist)
                n=int(hits.sum())
                assert np.all(hits[:n]) and not np.any(hits[n:]),(rid,stamp,n,limit)
                stat.astype('<f4',copy=False).tofile(static_out)
                stat[:n].astype('<f4',copy=False).tofile(ground_out)
                output.append((stamp,s_offset,len(stat),g_offset,n,dt))
                s_offset+=len(stat)
                g_offset+=n
                if counts['published']%200==0:
                    print(rid,'W2 frames',len(output),'static/ground',s_offset,g_offset,flush=True)
            assert counts['published']==len(output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        np.save(work/'index.npy',np.array(output,dtype=np.int64))
        (work/'summary.json').write_text(json.dumps({'counts':dict(counts),'output_frames':len(output),
                                  'original_ins_pair_limit_ms':MAX_MATCH_NS/1e6,
                                  'static_source':'W2 guarded ground merge, 0.22 m ray-classified ground, same existing dynamic filter for both maps'},
                                 ensure_ascii=False,indent=2)+'\n')
        print(rid,counts,'W2 frames',len(output),flush=True)


if __name__=='__main__':
    run()
