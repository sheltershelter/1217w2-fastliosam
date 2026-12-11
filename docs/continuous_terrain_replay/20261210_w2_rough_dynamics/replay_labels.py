"""Regenerate W2 with one common lidar stream and recorded INS-based motion."""
from collections import Counter
from contextlib import contextmanager
from pathlib import Path
import json
import os
import signal
import sqlite3
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


ROOT=Path('/home/shelter/ros2_ws')
FAST=ROOT/'docs/continuous_terrain_replay/20261210_xyzirt_fastlio/replay_data'
LIDAR='/rslidar_points_fairy'
MOTION='/odom_by_imu_gnss'
GROUND='/all_lidars_preprocessed_ground_ros'
W2='/static_point_ros'
DYNAMIC='/dynamic_point_ros'
OBSTACLE='/all_lidars_preprocessed_without_ground_ros'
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
    if cloud.width*cloud.height==0:
        return np.empty((0,3),dtype="<f4")
    assert not cloud.is_bigendian and cloud.header.frame_id=='veh'
    f={field.name:field for field in cloud.fields}
    assert all(f[k].datatype==7 for k in 'xyz')
    dtype=np.dtype({'names':list('xyz'),'formats':['<f4']*3,
                    'offsets':[f[k].offset for k in 'xyz'],'itemsize':cloud.point_step})
    a=np.ndarray((cloud.height,cloud.width),dtype,buffer=cloud.data,
                 strides=(cloud.row_step,cloud.point_step))
    points=np.column_stack([a[k].ravel() for k in 'xyz'])
    return points[np.isfinite(points).all(axis=1)]


def subtract_kept(source, kept):
    # The W2 filter copies points unchanged within the veh frame. Preserve
    # multiplicities, since several beams can have identical XYZ coordinates.
    point_key=np.dtype(('V',12))
    a=np.ascontiguousarray(source,dtype='<f4').view(point_key).reshape(-1)
    b=np.ascontiguousarray(kept,dtype='<f4').view(point_key).reshape(-1)
    unique,id_=np.unique(np.r_[a,b],return_inverse=True)
    count=np.bincount(id_[:len(a)],minlength=len(unique))-np.bincount(id_[len(a):],minlength=len(unique))
    assert np.all(count>=0)
    present=count>0
    return np.repeat(unique[present],count[present]).view('<f4').reshape(-1,3)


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
    rid,base,previous=sys.argv[1:]
    work=Path(base)
    source=Path(previous)/rid
    folder=ROOT/'bags'/f'mapping_2026-12-10_{rid}'
    index=np.load(source/'index.npy')
    known={int(row[0]):row for row in index}
    static=np.memmap(source/'static.xyz',dtype='<f4',mode='r').reshape(-1,3)
    for name in ('static.xyz','ground.xyz'):
        target=work/name
        if target.exists() or target.is_symlink():
            target.unlink()
        target.symlink_to(source/name)

    os.environ['ROS_LOG_DIR']=str(work/'ros_logs')
    rclpy.init()
    node=rclpy.create_node('offline_w2_partition_observer')
    pub=node.create_publisher(PointCloud2,LIDAR,5)
    cache={GROUND:{},OBSTACLE:{}}
    subs=[node.create_subscription(PointCloud2,t,lambda m,t=t:cache[t].__setitem__(ns(m),as_xyz(m)),10)
          for t in cache]
    counts=Counter()
    captured=[]
    def wait(pred,seconds):
        end=time.monotonic()+seconds
        while not pred() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
        return bool(pred())

    counts['stored_static_frames']=len(index)
    try:
        with (work/'dynamic.xyz').open('wb') as stream, launch(work,'preprocess','single_lidar_preprocess.launch.py',
                     'use_autoware_scan_ground_filter:=true','ground_voxel_leaf_size:=0.22') as proc:
            assert wait(lambda:pub.get_subscription_count()>0 and
                        all(node.count_publishers(topic)>0 for topic in cache),15.)
            offset=0
            for msg in read(folder,LIDAR,PointCloud2):
                assert proc.poll() is None
                stamp=ns(msg)
                key=stamp//1000*1000
                if stamp not in known:
                    continue
                row=known[stamp]
                pub.publish(msg)
                complete=lambda:all(key in v for v in cache.values())
                if not wait(complete,.65):
                    counts['transport_retry']+=1
                    pub.publish(msg)
                    assert wait(complete,1.),(rid,stamp)
                ground=cache[GROUND].pop(key)
                original=cache[OBSTACLE].pop(key)
                for v in cache.values():
                    for old in [i for i in v if i<key]:
                        v.pop(old)
                eligible=original[np.all(np.abs(original[:,:2])<40.,axis=1)]
                kept=static[row[1]:row[1]+row[2]]
                n=int(row[4])
                moving=subtract_kept(eligible,kept[n:])
                rejected_ground=subtract_kept(ground,kept[:n])
                result=np.concatenate([moving,rejected_ground])
                result.astype('<f4',copy=False).tofile(stream)
                captured.append((*map(int,row),offset,len(result),len(rejected_ground)))
                offset+=len(result)
                counts['verified_partitions']+=1
                if len(captured)%300==0:
                    print(rid,'verified W2 frames',len(captured),flush=True)
            assert len(captured)==len(index)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        np.save(work/'index.npy',np.array(captured,dtype=np.int64))
        (work/'summary.json').write_text(json.dumps({'counts':dict(counts),'output_frames':len(captured),
            'dynamic_obstacles':'Exact XYZ multiset of the same W2 preprocessed obstacle points minus stored static non-ground points within the occupancy grid. Compare recorded labels, without DDS dynamic-message dependency.',
            'rejected_ground':'Exact preprocessed ground multiset minus stored W2 retained ground.'},
            ensure_ascii=False,indent=2)+'\n')
        print(rid,counts,flush=True)


if __name__=='__main__':
    run()
