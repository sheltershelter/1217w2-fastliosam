"""Installed-node regression via loopback GCAN; never connects to vehicle hardware."""
import collections
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

assert os.environ.get('ROS_DOMAIN_ID') == '94'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
root = Path('/home/shelter/ros2_ws')
out = Path(__file__).resolve().parent
server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.bind(('127.0.0.1', 0))
server.listen(1)
server.settimeout(.1)
port = server.getsockname()[1]
stop = threading.Event()
frames, reports, server_errors = [], [], []
started = time.monotonic()


def serve():
    conn = None
    try:
        while not stop.is_set():
            try:
                conn, address = server.accept()
                assert address[0] == '127.0.0.1'
                break
            except socket.timeout:
                continue
        if conn is None:
            return
        conn.settimeout(.002)
        buf = bytearray()
        next_status = 0.0
        while not stop.is_set():
            elapsed = time.monotonic() - started
            # 210 ms represents normal 200 ms reports with a small delay.
            if not 3.0 <= elapsed < 4.2 and elapsed >= next_status:
                data = bytes((0, 1, 1, 19, 0, 0, 0, 1))
                conn.sendall(bytes((8,)) + (0x211).to_bytes(4, 'big') + data)
                next_status = elapsed + .210
            try:
                chunk = conn.recv(4096)
                if not chunk:
                    break
                buf.extend(chunk)
                while len(buf) >= 13:
                    packet = bytes(buf[:13]); del buf[:13]
                    if int.from_bytes(packet[1:5], 'big') == 0x111:
                        v, w = struct.unpack('>hh', packet[5:9])
                        frames.append((time.monotonic()-started, v/1000, w/1000))
            except socket.timeout:
                continue
    except Exception as error:
        if not stop.is_set(): server_errors.append(repr(error))
    finally:
        if conn is not None: conn.close()


rclpy.init()
node = rclpy.create_node('scout_status_cadence_probe')
cmd_pub = node.create_publisher(Twist, '/status_probe/cmd_vel', 10)
brake_pub = node.create_publisher(Bool, '/status_probe/brake', 10)
node.create_subscription(
    String, '/status_probe/chassis_state',
    lambda msg: reports.append((time.monotonic()-started, json.loads(msg.data))),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
thread = threading.Thread(target=serve)
thread.start()
log = (out/'installed_node.log').open('w')
cmd = [str(root/'install/scout_mini_base/lib/scout_mini_base/scout_mini_node'),
       '--ros-args', '--params-file',
       str(root/'install/common/share/common/config/scout_mini_navigation_trial.yaml'),
       '-p', 'tcp_host:=127.0.0.1', '-p', f'tcp_port:={port}',
       '-p', 'command_topic:=/status_probe/cmd_vel',
       '-p', 'brake_topic:=/status_probe/brake',
       '-r', '/chassis/state:=/status_probe/chassis_state',
       '-r', '/chassis/measured_twist:=/status_probe/measured_twist']
process = None
try:
    process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    next_input = 0.0
    while time.monotonic()-started < 6.5:
        elapsed = time.monotonic()-started
        assert process.poll() is None, 'Installed node exited'
        if (elapsed < 3.8 or elapsed >= 4.9) and elapsed >= next_input:
            brake_pub.publish(Bool(data=False))
            msg = Twist(); msg.linear.x = .15
            cmd_pub.publish(msg)
            next_input = elapsed + .05
        rclpy.spin_once(node, timeout_sec=.002)
    assert not server_errors, server_errors
    windows = [('jittered_feedback', 1.0, 2.9, 'ACTIVE', True),
               ('feedback_lost', 3.5, 3.75, 'STATUS_TIMEOUT', False),
               ('feedback_recovered_no_new_inputs', 4.35, 4.8, 'WAITING_INPUTS', False),
               ('fresh_inputs_resumed', 5.3, 6.3, 'ACTIVE', True)]
    result = {'passed': True, 'endpoint': f'127.0.0.1:{port}',
              'status_timeout_sec': .3, 'nominal_test_status_interval_sec': .210,
              'command_timeout_sec': .25, 'windows': []}
    for name, start, end, expected_state, moving in windows:
        selected = [(v,w) for t,v,w in frames if start <= t <= end]
        states = collections.Counter(m['state'] for t,m in reports if start <= t <= end)
        assert len(selected) >= 5, (name, 'Too few CAN motion frames', len(selected))
        assert states and set(states) == {expected_state}, (name, dict(states))
        assert all((abs(v-.15)<1e-9 and w == 0) if moving else (v == 0 and w == 0)
                   for v,w in selected), (name, selected)
        result['windows'].append({'phase': name, 'CAN_motion_frames': len(selected),
                                  'state_counts': dict(states), 'all_motion_matches_expected': True})
    assert reports and all(m['status_timeout_sec'] == .3 for _,m in reports)
    assert any(m['last_input_reset_reason'] == 'STATUS_TIMEOUT' for _,m in reports)
    result['last_status'] = reports[-1][1]
    (out/'runtime_results.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    (out/'runtime_observations.json').write_text(json.dumps(
        {'CAN_motion_frames': frames, 'chassis_reports': reports}, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(result, indent=2, ensure_ascii=False))
finally:
    if process is not None:
        if process.poll() is None: process.send_signal(signal.SIGINT)
        try: process.wait(timeout=3)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
    stop.set(); thread.join(timeout=2); server.close(); log.close()
    node.destroy_node(); rclpy.shutdown()
