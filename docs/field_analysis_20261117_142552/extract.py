"""Read recorded CDR messages directly; never publish or replay vehicle commands."""
import csv
import json
import math
from pathlib import Path
import sqlite3
import struct

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path('/home/shelter/ros2_ws')
BAG = ROOT / 'bags/navigation_20261117_142552'
OUT = Path(__file__).resolve().parent
WANTED = {
    '/tracking/state', '/chassis/state', '/cmd_vel', '/brake', '/chassis/measured_twist',
    '/tf', '/tf_static', '/ndt_out/ndt_pose', '/odom_by_imu_gnss', '/rosout',
    '/local_planning/pdt_path_in_map', '/global_planning/path', '/move_base_simple/goal',
    '/grid_cost_map/local_occupancy_grid_map', '/rslidar_points_fairy',
    '/all_lidars_preprocessed_ros', '/initialpose',
}


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def main():
    rows = {topic: [] for topic in WANTED}
    classes = {}
    validated_cloud_types = set()
    for db in sorted(BAG.glob('*.db3')):
        with sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True) as conn:
            topics = {i: (name, kind) for i, name, kind in
                      conn.execute('SELECT id,name,type FROM topics') if name in WANTED}
            ids = ','.join(str(i) for i in topics)
            for timestamp, topic_id, data in conn.execute(
                    f'SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN ({ids}) ORDER BY timestamp'):
                name, kind = topics[topic_id]
                entry = {'t': timestamp/1e9}
                if kind == 'sensor_msgs/msg/PointCloud2':
                    # CDR encapsulation followed by Header stamp. Avoid decoding MBs of points.
                    endian = '<' if data[1] == 1 else '>'
                    sec, nanosec = struct.unpack_from(endian+'iI', data, 4)
                    entry['stamp_ns'] = sec*10**9 + nanosec
                    if name not in validated_cloud_types:
                        msg = deserialize_message(data, get_message(kind))
                        assert entry['stamp_ns'] == stamp(msg.header)
                        validated_cloud_types.add(name)
                else:
                    if kind not in classes:
                        classes[kind] = get_message(kind)
                    msg = deserialize_message(data, classes[kind])
                    if hasattr(msg, 'header'):
                        entry['stamp_ns'] = stamp(msg.header)
                    if name == '/chassis/state':
                        entry.update(json.loads(msg.data))
                    elif name == '/tracking/state':
                        entry['state'] = msg.data
                    elif name == '/cmd_vel':
                        entry.update(v=msg.linear.x, w=msg.angular.z)
                    elif name == '/brake':
                        entry['brake'] = msg.data
                    elif name == '/chassis/measured_twist':
                        entry.update(v=msg.twist.linear.x, w=msg.twist.angular.z)
                    elif name == '/odom_by_imu_gnss':
                        entry.update(v=msg.twist.twist.linear.x, w=msg.twist.twist.angular.z,
                                     x=msg.pose.pose.position.x, y=msg.pose.pose.position.y)
                    elif name == '/rosout':
                        entry.update(node=msg.name, level=msg.level, text=msg.msg, log_stamp_ns=stamp(msg))
                    elif name in ('/tf', '/tf_static'):
                        entry['transforms'] = [
                            {'stamp_ns': stamp(x.header), 'parent': x.header.frame_id,
                             'child': x.child_frame_id, 'x': x.transform.translation.x,
                             'y': x.transform.translation.y, 'yaw': yaw(x.transform.rotation)}
                            for x in msg.transforms]
                    elif name in ('/ndt_out/ndt_pose', '/move_base_simple/goal', '/initialpose'):
                        pose = msg.pose.pose if name == '/initialpose' else msg.pose
                        entry.update(x=pose.position.x, y=pose.position.y, yaw=yaw(pose.orientation))
                    elif kind == 'nav_msgs/msg/Path':
                        entry.update(n=len(msg.poses), xy=[(p.pose.position.x,p.pose.position.y)
                                                         for p in msg.poses])
                    elif kind == 'nav_msgs/msg/OccupancyGrid':
                        entry.update(width=msg.info.width, height=msg.info.height,
                                     resolution=msg.info.resolution)
                rows[name].append(entry)
        print('Read', db.name, flush=True)
    for name, entries in rows.items():
        entries.sort(key=lambda r: r['t'])
        if name in ('/chassis/state','/tracking/state','/cmd_vel','/brake','/chassis/measured_twist'):
            keys = sorted(set().union(*(r.keys() for r in entries))) if entries else ['t']
            with (OUT/(name.strip('/').replace('/','_')+'.csv')).open('w') as f:
                writer = csv.DictWriter(f, fieldnames=keys)
                writer.writeheader()
                writer.writerows(entries)
    (OUT/'messages.json').write_text(json.dumps(rows, separators=(',', ':')))
    print({k:len(v) for k,v in sorted(rows.items())})


if __name__ == '__main__':
    main()
