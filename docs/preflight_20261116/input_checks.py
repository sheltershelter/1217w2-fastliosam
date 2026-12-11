#!/usr/bin/env python3
"""Exercise real INS postprocessing methods and recorded data without ROS nodes/I/O."""
import collections
import json
import math
from pathlib import Path
import sqlite3
from types import SimpleNamespace
import sys

import yaml
from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

ROOT = Path('/home/shelter/ros2_ws')
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/'src/veh_io/deta100_process'))
from deta100_process.node import Deta100Process


class Sink:
    def __init__(self):
        self.last = None
        self.count = 0

    def publish(self, msg):
        self.last = msg
        self.count += 1


class Probe:
    def __init__(self):
        self.required_gnss_fix, self.max_status_age_sec = 6, 1.0
        self.pitch_offset, self.lever_x, self.lever_y, self.lever_z = 0.0, -0.1273, 0.0, 0.2511666667
        self.origin = None
        self.samples = {key: collections.deque(maxlen=10) for key in (
            'roll', 'pitch', 'yaw', 'altitude', 'vn', 've', 'vd',
            'ax', 'ay', 'az', 'wx', 'wy', 'wz')}
        self.angle_stats = {key: collections.deque(maxlen=10) for key in ('roll', 'pitch', 'yaw')}
        self.heading_status = self.heading_status_stamp = None
        self.last_error_time = 0.0
        self.ready = True
        self.reason = ''
        for name in ('imu_pub', 'odom_pub', 'odom_init_pub', 'gnss_pub', 'gnss_origin_pub'):
            setattr(self, name, Sink())

    def report_preparing(self, reason):
        self.ready, self.reason = False, reason

    def get_logger(self):
        return SimpleNamespace(info=lambda msg: None, warning=lambda msg: None)


for name in ('on_raw', 'process_state', 'publish_imu', 'publish_odometry', 'publish_gnss'):
    setattr(Probe, name, getattr(Deta100Process, name))
Probe.stamp_from_seconds = staticmethod(Deta100Process.stamp_from_seconds)


def example(heading=math.pi/2):
    f = dict(SYSTEM_STATUS=0, FILTER_STATUS=0x63, LATITUDE=math.radians(39.9),
             LONGITUDE=math.radians(116.3), HEIGHT=52.0, ROLL=0.0, PITCH=0.0,
             HEADING=heading, BODY_ACCELERATION_X=0.0, BODY_ACCELERATION_Y=0.0,
             BODY_ACCELERATION_Z=-9.81)
    for key in ('VELOCITY_NORTH', 'VELOCITY_EAST', 'VELOCITY_DOWN',
                'ANGULAR_VELOCITY_X', 'ANGULAR_VELOCITY_Y', 'ANGULAR_VELOCITY_Z'):
        f[key] = 0.0
    return f


def main():
    results = []
    probe = Probe()
    probe.heading_status, probe.heading_status_stamp = 4, 1000.0
    probe.process_state(example(), 1000.0)
    imu = probe.imu_pub.last
    assert imu is not None
    residual = imu.linear_acceleration.z-9.81
    results.append(dict(name='IMU_level_specific_force_matches_LeGO',
        passed=abs(residual) < 0.5, blocking=True,
        detail=f'level roll=pitch=0, input body_z=-9.81: output z={imu.linear_acceleration.z}; LeGO residual={residual} m/s^2'))
    probe = Probe()
    probe.heading_status, probe.heading_status_stamp = 4, 1000.0
    for i, yaw in enumerate((math.radians(179), math.radians(-179))):
        probe.process_state(example((math.pi/2-yaw) % (2*math.pi)), 1000.0+i*0.01)
    q = probe.imu_pub.last.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    results.append(dict(name='IMU_yaw_average_across_wrap', passed=abs(abs(yaw)-math.pi) < 0.05,
        blocking=True, detail=f'179 and -179 degree inputs -> {math.degrees(yaw)} degree output'))
    for db in sorted((ROOT/'src/bag').glob('*/*.db3')):
        con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
        tid = con.execute("select id from topics where name='/ins/raw'").fetchone()
        if not tid:
            continue
        probe, counts = Probe(), collections.Counter()
        for (data,) in con.execute('select data from messages where topic_id=? order by timestamp', tid):
            message = deserialize_message(data, String)
            counts[json.loads(message.data).get('msg')] += 1
            probe.on_raw(message)
        con.close()
        results.append(dict(name='recorded_bag_can_feed_current_postprocessor',
            passed=probe.odom_pub.count > 0, blocking=True,
            bag=db.parent.name, sys_state_messages=counts['MSG_SYS_STATE'],
            status_messages=counts['MSG_STATUS'], generated_odom=probe.odom_pub.count,
            generated_imu=probe.imu_pub.count, last_preparing_reason=probe.reason))
    metadata = ROOT/'src/map/2026-11-16/config.yaml'
    for entry in yaml.safe_load(metadata.read_text()):
        points = entry.get('gnss_points', [])
        if len(points) < 5:
            continue
        a, pairs = points[0], []
        for b in points[1:]:
            gx = math.radians(b['longitude']-a['longitude'])*6371000*math.cos(math.radians(a['latitude']))
            gy = math.radians(b['latitude']-a['latitude'])*6371000
            mx, my = b['map_x']-a['map_x'], b['map_y']-a['map_y']
            pairs.append((gx, gy, mx, my))
        angle = math.atan2(sum(gx*my-gy*mx for gx,gy,mx,my in pairs),
                           sum(gx*mx+gy*my for gx,gy,mx,my in pairs))
        c,s = math.cos(angle),math.sin(angle)
        errors = [math.hypot(c*gx-s*gy-mx, s*gx+c*gy-my) for gx,gy,mx,my in pairs]
        results.append(dict(name='saved_GNSS_map_pairs_consistency',
            passed=max(errors) <= 0.3, blocking=True, map=entry['name'],
            max_residual_m=max(errors), rms_residual_m=math.sqrt(sum(v*v for v in errors)/len(errors)),
            detail='0.3 m is the provisional test-plan maximum tracking error, not a certified localization tolerance.'))
    (OUT/'input_results.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')
    for item in results:
        print(json.dumps(item, ensure_ascii=False))
    if any(not item['passed'] for item in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
