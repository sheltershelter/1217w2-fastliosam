#!/usr/bin/env python3
"""Exercise the installed saver with synthetic clouds in an isolated ROS domain."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from std_srvs.srv import Trigger


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '94'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    evidence = Path(__file__).parent / 'evidence'
    rclpy.init()
    node = rclpy.create_node('map_saver_regression_probe')
    raw = node.create_publisher(PointCloud2, '/rslidar_points_fairy', qos_profile_sensor_data)
    maps = node.create_publisher(PointCloud2, '/laser_cloud_surround', qos_profile_sensor_data)
    client = node.create_client(Trigger, '/map_saver/save')

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def call_save():
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=4.0)
        assert future.done(), 'save service timed out'
        return future.result()

    fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(['x', 'y', 'z', 'intensity'])]
    expected = [(float(i), float(i+10), 0.25, float(i+20)) for i in range(5)]
    executable = Path(get_package_prefix('map_saver')) / 'lib/map_saver/map_saver'
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix='map_saver_probe_') as directory, (
                evidence / 'saver_runtime.log').open('w') as log:
            # No topic override: also verifies the C++ node's corrected default.
            process = subprocess.Popen([str(executable), '--ros-args',
                '-p', 'require_gnss:=false', '-p', 'wait_for_save_trigger:=true',
                '-p', 'save_timeout_sec:=30.0', '-p', 'map_dir:=' + directory],
                stdout=log, stderr=subprocess.STDOUT)
            assert client.wait_for_service(timeout_sec=8.0), 'service not discovered'
            deadline = time.monotonic() + 5.0
            while maps.get_subscription_count() < 1 and time.monotonic() < deadline:
                spin(0.1)
            assert maps.get_subscription_count() == 1
            assert raw.get_subscription_count() == 0
            for _ in range(5):
                header = Header(frame_id='map', stamp=node.get_clock().now().to_msg())
                raw.publish(create_cloud(header, fields, [(1000., 1000., 0., 99.)]))
                spin(0.1)
            rejected = call_save()
            assert not rejected.success, rejected.message
            assert not list(Path(directory).glob('*.pcd'))
            for _ in range(5):
                header = Header(frame_id='map', stamp=node.get_clock().now().to_msg())
                maps.publish(create_cloud(header, fields, expected))
                spin(0.1)
            saved = call_save()
            assert saved.success, saved.message
            process.wait(timeout=5.0)
            assert process.returncode == 0
            pcd, = Path(directory).glob('*.pcd')
            contents = pcd.read_text()
            points = np.loadtxt(contents.split('DATA ascii\n', 1)[1].splitlines())
            np.testing.assert_allclose(points, expected)
            (evidence / 'synthetic_saved_map.pcd').write_text(contents)
            result = {'domain': 94, 'localhost_only': True,
                      'raw_subscribers': 0, 'map_subscribers': 1,
                      'raw_only_save_rejected': True, 'saved_map_points': len(points),
                      'saved_coordinates_match': True, 'exit_code': process.returncode}
            (evidence / 'saver_runtime_result.json').write_text(json.dumps(result, indent=2)+'\n')
            print(json.dumps(result, indent=2))
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
