"""Exercise installed planning/control with private synthetic topics, domain 89.

No sensor/chassis driver is started. Control outputs are remapped to probe topics.
The loaded case adds real PointCloud2 payloads and a temporary rosbag recorder.
"""
import argparse
import copy
from collections import Counter
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

os.environ['ROS_DOMAIN_ID'] = '89'
os.environ['ROS_LOCALHOST_ONLY'] = '0'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from rcl_interfaces.msg import Log
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

OUT = Path(__file__).resolve().parent
WS = OUT.parent.parent
PREFIX = '/delivery_probe'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--loaded', action='store_true')
    parser.add_argument('--fault', choices=['none', 'pause', 'old_stamp', 'consumer_pause'], default='none')
    args = parser.parse_args()
    label = ('loaded' if args.loaded else 'light') + ('' if args.fault == 'none' else '_' + args.fault)
    result_dir = OUT / label
    result_dir.mkdir(exist_ok=True)
    procs, files = [], []
    rclpy.init()
    node = rclpy.create_node('navigation_delivery_probe')
    states, commands, logs, received_odom, paths = [], [], [], [], []
    diagnostics = {'local_planning': [], 'tracking': []}
    now = lambda: node.get_clock().now().nanoseconds / 1e9
    subscriptions = [
        node.create_subscription(String, PREFIX + '/state', lambda m: states.append((now(), m.data)), 10),
        node.create_subscription(Twist, PREFIX + '/cmd', lambda m: commands.append((now(), m.linear.x)), 10),
        node.create_subscription(Log, '/rosout', lambda m: logs.append((now(), m.name, m.msg)), 100),
        node.create_subscription(Odometry, PREFIX + '/odom', lambda m: received_odom.append(
            (now(), m.header.stamp.sec + m.header.stamp.nanosec / 1e9)), 10),
        node.create_subscription(NavPath, PREFIX + '/local_path', lambda m: paths.append((now(), len(m.poses))), 10),
    ]
    for name, topic in [('local_planning', '/local_planning/input_timing'), ('tracking', '/tracking/input_timing')]:
        subscriptions.append(node.create_subscription(String, topic,
            lambda msg, name=name: diagnostics[name].append(dict(receipt=now(), **json.loads(msg.data))),
            qos_profile_sensor_data))
    odom_pub = node.create_publisher(Odometry, PREFIX + '/odom', 10)
    tf_pub = node.create_publisher(TFMessage, '/tf', 100)
    pose_pub = node.create_publisher(PoseStamped, PREFIX + '/pose', 10)
    map_pub = node.create_publisher(OccupancyGrid, PREFIX + '/map', 10)
    goal_pub = node.create_publisher(PoseStamped, PREFIX + '/goal', 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    path_pub = node.create_publisher(NavPath, PREFIX + '/global_path', latched)

    def start(cmd, name):
        file = (result_dir / (name + '.log')).open('w')
        files.append(file)
        proc = subprocess.Popen(cmd, stdout=file, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(proc)
        return proc

    def node_args(binary, remaps):
        cmd = [str(WS / binary), '--ros-args', '--params-file',
               str(WS / 'src/common/config/scout_mini_navigation_trial.yaml')]
        for source, destination in remaps.items():
            cmd.extend(['-r', source + ':=' + destination])
        return cmd

    timer_handles = []
    published = Counter()
    data_begin = None
    goal_time = None
    try:
        start(node_args('install/local_planning/lib/local_planning/local_planning', {
            '/odom_by_imu_gnss': PREFIX + '/odom', '/global_planning/path': PREFIX + '/global_path',
            '/grid_cost_map/local_occupancy_grid_map': PREFIX + '/map',
            '/local_planning/pdt_path_in_map': PREFIX + '/local_path',
        }), 'local_planning')
        start(node_args('install/tracking/lib/tracking/main_path_follow', {
            '/odom_by_imu_gnss': PREFIX + '/odom', '/move_base_simple/goal': PREFIX + '/goal',
            '/ndt_out/ndt_pose': PREFIX + '/pose', '/local_planning/pdt_path_in_map': PREFIX + '/local_path',
            '/cmd_vel': PREFIX + '/cmd', '/brake': PREFIX + '/brake', '/tracking/state': PREFIX + '/state',
        }), 'tracking')
        if args.loaded:
            clouds = []
            db = WS / 'bags/navigation_20261117_142552/navigation_20261117_142552_0.db3'
            with sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True) as conn:
                for topic in ['/rslidar_points_fairy', '/all_lidars_preprocessed_ros']:
                    tid = conn.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()[0]
                    raw = conn.execute('SELECT data FROM messages WHERE topic_id=? LIMIT 1', (tid,)).fetchone()[0]
                    clouds.append(deserialize_message(raw, PointCloud2))
            cloud_publishers = [node.create_publisher(PointCloud2, PREFIX + '/cloud_' + str(i), 1)
                                for i in range(4)]
            def publish_clouds():
                stamp = node.get_clock().now().to_msg()
                for i, pub in enumerate(cloud_publishers):
                    msg = clouds[0 if i == 0 else 1]
                    msg.header.stamp = stamp
                    pub.publish(msg)
                    published['cloud_' + str(i)] += 1
            timer_handles.append(node.create_timer(.1, publish_clouds))
            bagdir = Path('/tmp/odometry_delivery_probe') / ('navigation_load_' + str(time.time_ns()))
            qos_file = result_dir / 'recorder_qos.yaml'
            qos_file.write_text(''.join(f'{PREFIX}/cloud_{i}:\n  reliability: best_effort\n  history: keep_last\n  depth: 5\n'
                                        for i in range(4)))
            start(['ros2', 'bag', 'record', '-o', str(bagdir), '--max-cache-size', '67108864',
                   '--qos-profile-overrides-path', str(qos_file), PREFIX + '/odom',
                   PREFIX + '/state', PREFIX + '/cmd', PREFIX + '/local_path',
                   '/local_planning/input_timing', '/tracking/input_timing',
                   *[PREFIX + '/cloud_' + str(i) for i in range(4)]], 'recorder')

        def publish_odom():
            elapsed = time.monotonic() - begin
            inject = 7.0 <= elapsed <= 7.8
            if args.fault == 'pause' and inject:
                published['injected_odom_pause_ticks'] += 1
                return
            m = Odometry()
            m.header.stamp = node.get_clock().now().to_msg()
            if args.fault == 'old_stamp' and inject:
                m.header.stamp = Time(nanoseconds=node.get_clock().now().nanoseconds - 700000000).to_msg()
                published['injected_old_stamp_messages'] += 1
            m.header.frame_id = 'odom'
            m.child_frame_id = 'veh'
            m.pose.pose.orientation.w = 1.
            m.twist.twist.linear.x = .2
            odom_pub.publish(m)
            published['odom'] += 1

        def publish_pose():
            m = PoseStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = 'map'
            m.pose.orientation.w = 1.
            pose_pub.publish(m)
            tf = TransformStamped()
            tf.header = copy.deepcopy(m.header)
            tf.child_frame_id = 'veh'
            tf.transform.rotation.w = 1.
            tf_pub.publish(TFMessage(transforms=[tf]))

        def publish_map():
            m = OccupancyGrid()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = 'veh'
            m.info.resolution = .3
            m.info.width = m.info.height = 100
            m.info.origin.position.x = m.info.origin.position.y = -15.
            m.info.origin.orientation.w = 1.
            m.data = [0] * 10000
            map_pub.publish(m)

        timer_handles.extend([node.create_timer(.01, publish_odom), node.create_timer(.05, publish_pose),
                              node.create_timer(.1, publish_map)])
        begin = time.monotonic()
        goal_sent = path_sent = False
        process_paused = process_resumed = False
        while time.monotonic() - begin < 13:
            rclpy.spin_once(node, timeout_sec=.005)
            if args.fault == 'consumer_pause':
                if not process_paused and time.monotonic() - begin > 7:
                    os.killpg(procs[0].pid, signal.SIGSTOP)
                    process_paused = True
                if process_paused and not process_resumed and time.monotonic() - begin > 7.8:
                    os.killpg(procs[0].pid, signal.SIGCONT)
                    process_resumed = True
            if not goal_sent and time.monotonic() - begin > 2:
                goal = PoseStamped()
                goal.header.stamp = node.get_clock().now().to_msg()
                goal.header.frame_id = 'map'
                goal.pose.position.x = 25.
                goal.pose.orientation.w = 1.
                goal_pub.publish(goal)
                goal_sent = True
                goal_time = time.monotonic()
            if goal_sent and not path_sent and time.monotonic() - goal_time > .2:
                path = NavPath()
                path.header = copy.deepcopy(goal.header)
                for i in range(51):
                    pose = PoseStamped()
                    pose.header = copy.deepcopy(path.header)
                    pose.pose.position.x = i * .5
                    pose.pose.orientation.w = 1.
                    path.poses.append(pose)
                path_pub.publish(path)
                path_sent = True
                data_begin = now() + 1.
        assert all(p.poll() is None for p in procs), 'An isolated process exited early'
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGCONT)
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        for file in files:
            file.close()
        node.destroy_node()
        rclpy.shutdown()
    result = {'label': label, 'domain': 89, 'localhost_only': False,
              'fault': args.fault,
              'hardware_started': False, 'control_outputs_remapped': True,
              'published': dict(published),
              'steady_tracking_states': dict(Counter(state for t, state in states if t > data_begin)),
              'consumer_freshness_warnings': [dict(t=t, node=name, text=text) for t, name, text in logs
                                             if t > data_begin and 'stale input' in text],
              'max_command_mps': max(v for t, v in commands if t > data_begin),
              'empty_paths_after_warmup': sum(n == 0 for t, n in paths if t > data_begin),
              'recorder_odom_max_age_sec': max(t - stamp for t, stamp in received_odom if t > data_begin)}
    result['input_diagnostics'] = {}
    for name, samples in diagnostics.items():
        steady = [x for x in samples if x['receipt'] > data_begin]
        assert len(steady) > 20, f'Missing new input diagnostics for {name}'
        result['input_diagnostics'][name] = {
            'count': len(steady),
            'max_loop_gap_ms': max(x['loop_gap_ms'] for x in steady),
            'max_work_ms': max(x['work_ms'] for x in steady),
            'max_work_cpu_ms': max(x['work_cpu_ms'] for x in steady),
            'max_spin_ms': max(x['spin_ms'] for x in steady),
            'max_odom_entry_age_sec': max(x['odom_entry_age_sec'] for x in steady),
            'max_odom_since_callback_sec': max(x['odom_since_callback_sec'] for x in steady),
            'max_odom_accepted_age_sec': max(x['odom_accepted_age_sec'] for x in steady),
        }
        assert all(a['odom_callback_count'] <= b['odom_callback_count'] for a, b in zip(steady, steady[1:]))
        if args.fault == 'pause':
            assert any(x['odom_since_callback_sec'] > .5 and x['odom_entry_age_sec'] < .15 for x in steady)
        if args.fault == 'old_stamp':
            assert any(x['odom_entry_age_sec'] > .6 and x['odom_since_callback_sec'] < .2 for x in steady)
        if args.fault == 'consumer_pause' and name == 'local_planning':
            assert any(x['loop_gap_ms'] > 500 or x['work_ms'] > 500 for x in steady)
    if args.fault == 'none':
        assert set(result['steady_tracking_states']) == {'TRACKING: '}, result
        assert result['empty_paths_after_warmup'] == 0
    elif args.fault != 'consumer_pause':
        assert any(k.startswith('BLOCKED') for k in result['steady_tracking_states']), result
    (result_dir / 'input_diagnostics.json').write_text(json.dumps(diagnostics, indent=2) + '\n')
    (result_dir / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
