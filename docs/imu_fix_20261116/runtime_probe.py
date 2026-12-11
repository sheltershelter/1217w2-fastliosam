"""Test installed postprocessor on private localhost DDS topics, no drivers."""
import json
import math
import os
import signal
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from ament_index_python.packages import get_package_prefix

OUT = Path(__file__).resolve().parent
PREFIX = '/imu_fix_20261116'
executable = Path(get_package_prefix('deta100_process'))/'lib/deta100_process/deta100_process'
assert str(executable).startswith('/home/shelter/ros2_ws/install/')
args = [str(executable), '--ros-args', '-r', '__node:=isolated_imu_contract',
        '-p', 'input_topic:='+PREFIX+'/raw']
for topic in ('imu/raw_data', 'odom_by_imu_gnss', 'odom_by_imu_gnss_init', 'gnss', 'gnss_origin'):
    args += ['-r', '/'+topic+':='+PREFIX+'/'+topic]
assert os.environ['ROS_DOMAIN_ID'] == '173' and os.environ['ROS_LOCALHOST_ONLY'] == '1'
rclpy.init()
node = Node('imu_contract_probe')
pub = node.create_publisher(String, PREFIX+'/raw', 100)
received = []
sub = node.create_subscription(Imu, PREFIX+'/imu/raw_data', received.append, 100)
log = (OUT/'runtime_node.log').open('w')
process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
try:
    deadline = time.monotonic()+10
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    assert pub.get_subscription_count() > 0, 'installed node did not subscribe'
    f = dict(SYSTEM_STATUS=0, FILTER_STATUS=0x63, LATITUDE=.7, LONGITUDE=2., HEIGHT=50.,
             ROLL=0., PITCH=0., BODY_ACCELERATION_X=0., BODY_ACCELERATION_Y=0.,
             BODY_ACCELERATION_Z=-9.81, ANGULAR_VELOCITY_X=1., ANGULAR_VELOCITY_Y=2.,
             ANGULAR_VELOCITY_Z=3., VELOCITY_NORTH=0., VELOCITY_EAST=0., VELOCITY_DOWN=0.)
    for i in range(20):
        stamp = 1000.+i*.01
        pub.publish(String(data=json.dumps(dict(msg='MSG_STATUS', ts=stamp, fields=dict(FILTER_STATUS=4)))))
        f['HEADING'] = math.pi/2-math.radians(179 if i % 2 == 0 else -179)
        pub.publish(String(data=json.dumps(dict(msg='MSG_SYS_STATE', ts=stamp, fields=f))))
        rclpy.spin_once(node, timeout_sec=.03)
    deadline = time.monotonic()+5
    while len(received) < 20 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    assert len(received) == 20, len(received)
    imu = received[-1]
    q = imu.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    assert imu.header.frame_id == 'imu_link'
    assert abs(imu.linear_acceleration.z-9.81) < 1e-10
    assert abs(abs(yaw)-math.pi) < 1e-10
    assert imu.angular_velocity.y == -2. and imu.angular_velocity.z == -3.
    result = dict(passed=True, executable=str(executable), received=len(received),
                  frame_id=imu.header.frame_id, level_residual_mps2=imu.linear_acceleration.z-9.81,
                  wrap_mean_degrees=math.degrees(yaw), yaw_variance_rad2=imu.orientation_covariance[8],
                  gyro_flu=[imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z])
    (OUT/'runtime_results.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
finally:
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
    log.close()
    node.destroy_node()
    rclpy.shutdown()
