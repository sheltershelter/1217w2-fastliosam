#!/usr/bin/env python3
"""Exercise installed NDT manual initialization on localhost/domain 98 only.

The new PCD is also used as a synthetic identity-pose scan. This checks startup,
manual initialization and TF publication, not real-world localization accuracy.
No driver, planner, controller or command publisher is started.
"""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np

os.environ['ROS_DOMAIN_ID'] = '98'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent.parent
MAP = WORKSPACE / 'src/map/2026-11-17_14-32-40/2026-11-17_14-35-35.pcd'


def main():
    procs, files = [], []
    rclpy.init()
    node = rclpy.create_node('manual_localization_probe')
    maps, poses, transforms = [], [], []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    subs = [
        node.create_subscription(PointCloud2, '/global_laser_cloud_map', maps.append, latched),
        node.create_subscription(PoseStamped, '/ndt_out/ndt_pose', poses.append, 10),
        node.create_subscription(TFMessage, '/tf', lambda m: transforms.extend(
            t for t in m.transforms if t.header.frame_id == 'odom' and t.child_frame_id == 'veh'), 10),
    ]
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    scan_pub = node.create_publisher(PointCloud2, '/all_lidars_preprocessed_ros', qos_profile_sensor_data)

    def spin_until(predicate, seconds=8):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert predicate(), 'Timed out waiting for isolated NDT probe'

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    def start(binary, parameters):
        logfile = (ROOT / (binary + '.log')).open('w')
        files.append(logfile)
        cmd = [str(WORKSPACE / 'install/ndt_localizer/lib/ndt_localizer' / binary), '--ros-args']
        for key, value in parameters.items():
            cmd += ['-p', f'{key}:={value}']
        proc = subprocess.Popen(cmd, stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(proc)
        return proc

    try:
        loader = start('map_loader', {'map_file': str(MAP)})
        ndt = start('ndt_localizer_core', {
            'map_file': str(MAP), 'use_gnss': 'false',
            'map_voxel_leaf_size': '0.5', 'voxel_leaf_size': '0.5',
            'resolution': '2.0', 'trans_epsilon': '0.005', 'step_size': '0.1',
            'max_iterations': '30', 'converged_param_transform_probability': '3.0',
        })
        spin_until(lambda: bool(maps) and scan_pub.get_subscription_count() >= 1)
        client = node.create_client(GetParameters, '/ndt_localizer_core/get_parameters')
        assert client.wait_for_service(timeout_sec=5)
        request = GetParameters.Request()
        request.names = ['use_gnss', 'initial_heading_target_file']
        future = client.call_async(request)
        spin_until(future.done)
        values = future.result().values
        assert values[0].bool_value is False and values[1].string_value == ''

        scan = copy.deepcopy(maps[0])
        scan.header.frame_id = 'veh'
        # The manual-pose callback sets Z to the nearest voxelized map point.
        # Use the same known height for this synthetic scan's true translation.
        fields = {field.name: field.offset for field in scan.fields}
        xyz = np.ndarray((scan.width * scan.height,), dtype=np.dtype({
            'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
            'offsets': [fields[k] for k in ('x', 'y', 'z')],
            'itemsize': scan.point_step}), buffer=scan.data)
        coordinates = np.column_stack([xyz[k] for k in ('x', 'y', 'z')])
        _, inverse, counts = np.unique(np.floor(coordinates / 0.5).astype(np.int64),
                                       axis=0, return_inverse=True, return_counts=True)
        centroids = np.column_stack([np.bincount(inverse, weights=coordinates[:, i]) / counts
                                    for i in range(3)])
        true_z = float(centroids[np.argmin(np.sum(centroids[:, :2] ** 2, axis=1)), 2])
        xyz['z'] -= true_z
        for _ in range(3):
            scan.header.stamp = node.get_clock().now().to_msg()
            scan_pub.publish(scan)
            spin_for(0.2)
        assert ndt.poll() is None and loader.poll() is None
        assert not transforms and not poses, 'NDT must wait for a manual initial pose'

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.pose.orientation.w = 1.0
        initial.publish(pose)
        spin_for(0.3)
        for _ in range(10):
            scan.header.stamp = node.get_clock().now().to_msg()
            scan_pub.publish(scan)
            spin_for(0.2)
            if poses and transforms:
                break
        spin_until(lambda: bool(poses) and bool(transforms))
        result = {
            'ros_domain_id': os.environ['ROS_DOMAIN_ID'], 'localhost_only': True,
            'hardware_started': False, 'use_gnss': values[0].bool_value,
            'heading_target': values[1].string_value,
            'loaded_map_points': maps[0].width * maps[0].height,
            'no_pose_or_vehicle_tf_before_manual_initialization': True,
            'pose_messages_after_manual_initialization': len(poses),
            'odom_to_veh_transforms_after_manual_initialization': len(transforms),
            'pose_frame': poses[-1].header.frame_id,
            'synthetic_true_translation_z': true_z,
            'synthetic_result_xyz': [getattr(poses[-1].pose.position, k) for k in ('x', 'y', 'z')],
            'limitation': 'Synthetic PCD-as-scan test; does not validate real vehicle localization.',
        }
        (ROOT / 'manual_runtime_result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        for logfile in files:
            logfile.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
