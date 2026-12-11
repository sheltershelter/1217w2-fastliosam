"""Record FAST-LIO2 poses while feeding original XYZIRT and IMU in sensor time."""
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
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header
from builtin_interfaces.msg import Time


BAGS = Path('/home/shelter/ros2_ws/bags')
LIDAR = '/rslidar_points_fairy'
IMU = '/imu/raw_data'
OUTPUT_FIELDS = {
    'x': (0, PointField.FLOAT32), 'y': (4, PointField.FLOAT32),
    'z': (8, PointField.FLOAT32), 'intensity': (12, PointField.FLOAT32),
    'time': (16, PointField.FLOAT32), 'ring': (20, PointField.UINT16),
}
OUT_DTYPE = np.dtype({
    'names': list(OUTPUT_FIELDS), 'formats': ['<f4']*5+['<u2'],
    'offsets': [v[0] for v in OUTPUT_FIELDS.values()], 'itemsize':24,
})
INPUT_FIELDS = [('x','<f4',7),('y','<f4',7),('z','<f4',7),('intensity','<f4',7),
                ('ring','<u2',4),('timestamp','<f8',8)]


def stamp(h):
    return h.stamp.sec*10**9+h.stamp.nanosec


def bag_messages(folder, topic):
    databases = sorted(folder.glob('*.db3'), key=lambda p:int(p.stem.rsplit('_',1)[-1]))
    for file in databases:
        with sqlite3.connect(file.as_uri()+'?mode=ro',uri=True) as db:
            topic_id = db.execute('SELECT id FROM topics WHERE name=?',(topic,)).fetchone()[0]
            for (blob,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(topic_id,)):
                yield blob


def prepare_scan(msg, fields):
    assert msg.header.frame_id == 'rslidar_link'
    assert msg.width == 48 and not msg.is_bigendian
    if msg.height < 1200:
        return 'incomplete_sweep', None, None, None
    offsets = {f.name:(f.offset,f.datatype,f.count) for f in msg.fields}
    assert all(offsets[name][1:]==(kind,1) for name,_,kind in INPUT_FIELDS), offsets
    dtype = np.dtype({
        'names':[n for n,_,_ in INPUT_FIELDS], 'formats':[f for _,f,_ in INPUT_FIELDS],
        'offsets':[offsets[n][0] for n,_,_ in INPUT_FIELDS], 'itemsize':msg.point_step,
    })
    assert len(msg.data)==msg.width*msg.height*msg.point_step and msg.row_step==msg.width*msg.point_step
    data = np.frombuffer(msg.data, dtype=dtype)
    absolute = data['timestamp']
    if not np.isfinite(absolute).all() or np.any(data['ring']>=48):
        return 'invalid_field', None, None, None
    first_sec, last_sec = float(absolute.min()), float(absolute.max())
    header_sec = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
    span = last_sec-first_sec
    if not 0.065 <= span <= 0.130 or abs(first_sec-header_sec) > 0.012:
        return 'invalid_native_time_span', None, None, None
    valid = np.isfinite(data['x']) & np.isfinite(data['y']) & np.isfinite(data['z']) & np.isfinite(data['intensity'])
    ordered = absolute[valid].argsort(kind='stable')
    point_data = data[valid][ordered]
    begin = int(round(first_sec*1e9))
    finish = int(round(last_sec*1e9))
    relative = np.empty(len(point_data),dtype=OUT_DTYPE)
    for key in ('x','y','z','intensity','ring'):
        relative[key] = point_data[key]
    relative['time'] = point_data['timestamp']-first_sec
    sec, nsec = divmod(begin,10**9)
    clean = PointCloud2(header=Header(stamp=Time(sec=sec,nanosec=nsec),frame_id='rslidar_link'),
                         height=1,width=len(relative),fields=fields,is_bigendian=False,
                         point_step=relative.itemsize,row_step=relative.nbytes,
                         data=relative.tobytes(),is_dense=True)
    return None,begin,finish,clean


@contextmanager
def mapping(directory):
    with (directory/'fastlio.log').open('w') as log:
        child = subprocess.Popen([str(directory/'fastlio_mapping'),'--ros-args','--params-file',
                                  str(directory/'fastlio.yaml')],cwd=directory,stdout=log,
                                 stderr=subprocess.STDOUT,start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(6)


def main():
    run, directory = sys.argv[1], Path(sys.argv[2])
    folder = BAGS/f'mapping_2026-12-10_{run}'
    os.environ['ROS_LOG_DIR'] = str(directory/'ros_logs')
    all_imu = [deserialize_message(v,Imu) for v in bag_messages(folder,IMU)]
    imu_ns = np.array([stamp(m.header) for m in all_imu],dtype=np.int64)
    assert np.all(np.diff(imu_ns)>0)
    imu_gaps = np.r_[0,np.cumsum(np.diff(imu_ns)>50_000_000)]
    fields = [PointField(name=name,offset=offset,datatype=kind,count=1)
              for name,(offset,kind) in OUTPUT_FIELDS.items()]
    counts = Counter()
    outgoing = []
    dropped = []
    poses = []
    rclpy.init()
    node = rclpy.create_node('offline_xyzirt_fastlio_feed')
    lidar_pub = node.create_publisher(PointCloud2, '/velodyne_points_fairy', 12)
    imu_pub = node.create_publisher(Imu, IMU, 200)
    def odometry(msg):
        assert (msg.header.frame_id, msg.child_frame_id)==('camera_init','body')
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        row = (stamp(msg.header),p.x,p.y,p.z,q.x,q.y,q.z,q.w)
        poses.append(row)
        trajectory.write(','.join(map(str,row))+'\n')
    sub = node.create_subscription(Odometry,'/Odometry',odometry,20)
    def spin_until(end, predicate):
        while time.monotonic()<end and not predicate():
            rclpy.spin_once(node,timeout_sec=.006)

    try:
        with (directory/'trajectory.csv').open('w', buffering=1) as trajectory, mapping(directory) as child:
            trajectory.write('stamp_ns,x,y,z,qx,qy,qz,qw\n')
            ready = lambda: (lidar_pub.get_subscription_count()>=1 and imu_pub.get_subscription_count()>=1 and
                             node.count_publishers('/Odometry')>=1)
            spin_until(time.monotonic()+20, lambda: ready() or child.poll() is not None)
            if not ready():
                raise RuntimeError(f'FAST-LIO2 did not connect in ROS domain {os.getenv("ROS_DOMAIN_ID")}')
            print(f'{run}: FAST-LIO2 ready, IMU samples {len(all_imu)}',flush=True)
            i = None
            previous_begin = 0
            for blob in bag_messages(folder,LIDAR):
                if child.poll() is not None:
                    raise RuntimeError(f'{run}: FAST-LIO2 exited while replaying ({child.returncode})')
                raw=deserialize_message(blob,PointCloud2)
                t_raw=stamp(raw.header)
                counts['read']+=1
                reason,begin,finish,msg = prepare_scan(raw,fields)
                if reason is None:
                    lo=int(np.searchsorted(imu_ns,begin,side='right'))-1
                    hi=int(np.searchsorted(imu_ns,finish,side='left'))
                    if lo<0 or hi>=len(imu_ns):
                        reason='outside_imu_coverage'
                    elif imu_gaps[lo]!=imu_gaps[hi]:
                        reason='imu_gap_in_scan'
                    elif begin <= previous_begin:
                        reason='nonmonotonic_scan_start'
                if reason is not None:
                    dropped.append((t_raw,reason))
                    counts[reason]+=1
                    continue
                previous_begin=begin
                if i is None:
                    i=int(np.searchsorted(imu_ns,begin-250_000_000))
                upto=int(np.searchsorted(imu_ns,finish+15_000_000,side='right'))
                while i<upto:
                    imu_pub.publish(all_imu[i])
                    i+=1
                lidar_pub.publish(msg)
                counts['published']+=1
                outgoing.append((t_raw,begin,finish))
                ack=lambda: bool(poses) and poses[-1][0]>=finish-6_000_000
                spin_until(time.monotonic()+(.105 if counts['published']<=9 else .62),
                           lambda: ack() or child.poll() is not None)
                if not ack():
                    counts['pose_ack_timeout']+=1
                if counts['published']%150==0:
                    print(f'{run}: published {counts["published"]}, poses {len(poses)}, waits {counts["pose_ack_timeout"]}',flush=True)
            spin_until(time.monotonic()+1.0,lambda:False)
            assert counts['read']>0 and counts['published']>0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        np.save(directory/'scan_times.npy',np.asarray(outgoing,dtype=np.int64))
        np.savez_compressed(directory/'imu.npz',stamp_ns=imu_ns,
                            acceleration=np.array([[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z] for m in all_imu]),
                            angular_velocity=np.array([[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z] for m in all_imu]))
        report={'run':run,'counts':dict(counts),'poses':len(poses),'dropped':dropped,
                'imu_gaps_over_50ms':[(int(imu_ns[i]),int(imu_ns[i+1]))
                                      for i in np.flatnonzero(np.diff(imu_ns)>50_000_000)]}
        (directory/'replay.json').write_text(json.dumps(report,indent=2)+'\n')
        print(run,report['counts'],'poses',len(poses),flush=True)


if __name__=='__main__':
    main()
