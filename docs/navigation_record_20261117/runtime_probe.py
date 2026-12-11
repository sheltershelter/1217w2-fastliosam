#!/usr/bin/env python3
"""Test the installed recorder on synthetic localhost topics; no vehicle nodes."""
import hashlib
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '95'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    workspace = Path('/home/shelter/ros2_ws')
    evidence = Path(__file__).parent
    params = workspace / 'src/common/config/scout_mini_navigation_trial.yaml'
    rclpy.init()
    node = rclpy.create_node('navigation_recorder_probe')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = node.create_publisher(String, '/tracking/state', retained)
    static = node.create_publisher(TFMessage, '/tf_static', retained)
    command = node.create_publisher(Twist, '/cmd_vel', 10)
    transform = TransformStamped()
    transform.header.frame_id = 'probe_map'
    transform.child_frame_id = 'probe_sensor'
    transform.transform.rotation.w = 1.0
    # Publish only once, BEFORE recorder discovery: this exercises retained QoS.
    state.publish(String(data='TRACKING: synthetic probe'))
    static.publish(TFMessage(transforms=[transform]))
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix='navigation_record_probe_') as directory:
            bag = Path(directory) / 'bag'
            snapshot = Path(directory) / 'bag_context'
            with (evidence / 'runtime_probe.log').open('w') as log:
                process = subprocess.Popen([
                    'ros2', 'launch', 'running', 'record_navigation.launch.py',
                    'bag_dir:=' + str(bag), 'navigation_params_file:=' + str(params),
                    'record_sensors:=false',
                    'map_file:=' + str(workspace / 'src/map/2026-11-17_11-22-07/2026-11-17_11-22-08.pcd'),
                ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                deadline = time.monotonic() + 10.0
                while (command.get_subscription_count() < 1 or
                       state.get_subscription_count() < 1 or static.get_subscription_count() < 1):
                    assert process.poll() is None, 'recorder exited early'
                    assert time.monotonic() < deadline, 'recorder discovery timed out'
                    rclpy.spin_once(node, timeout_sec=0.1)
                for _ in range(20):
                    msg = Twist()
                    msg.linear.x = 0.5
                    command.publish(msg)
                    rclpy.spin_once(node, timeout_sec=0.05)
                time.sleep(0.5)
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=15.0)
            assert process.returncode == 0, process.returncode
            metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
            counts = {item['topic_metadata']['name']: item['message_count']
                      for item in metadata['topics_with_message_count']}
            for topic in ('/cmd_vel', '/tracking/state', '/tf_static'):
                assert counts.get(topic, 0) > 0, counts
            with sqlite3.connect(str(next(bag.glob('*.db3')))) as database:
                assert database.execute('SELECT COUNT(*) FROM messages').fetchone()[0] > 0
            manifest = json.loads((snapshot / 'manifest.json').read_text())
            assert manifest['record_sensors'] is False
            assert '/rslidar_points_fairy' not in manifest['topics']
            assert len(manifest['files']) == 5  # YAML, QoS, PCD, GNSS YAML, heading file.
            for item in manifest['files']:
                assert hashlib.sha256(Path(item['snapshot']).read_bytes()).hexdigest() == item['sha256']
            assert (snapshot / 'navigation_params.yaml').read_bytes() == params.read_bytes()
            result = {'domain': 95, 'localhost_only': True, 'exit_code': process.returncode,
                      'messages': counts, 'late_retained_state_and_tf_received': True,
                      'map_and_config_hashes_match': True, 'snapshot_file_count': 5,
                      'record_sensors_false_omits_raw_clouds': True}
            (evidence / 'runtime_result.json').write_text(json.dumps(result, indent=2) + '\n')
            print(json.dumps(result, indent=2))
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
