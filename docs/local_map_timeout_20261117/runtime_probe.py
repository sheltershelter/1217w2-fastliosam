"""Check installed preprocessing on a recorded cloud in a localhost-only domain."""
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

ROOT=Path('/home/shelter/ros2_ws')
OUT=Path(__file__).resolve().parent


def packed(msg):
    fields={f.name:f.offset for f in msg.fields}
    dtype=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,
                    'offsets':[fields[n] for n in ['x','y','z','intensity']], 'itemsize':msg.point_step})
    points=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,
                      strides=(msg.row_step,msg.point_step)).reshape(-1)
    return np.column_stack([points[n] for n in ['x','y','z','intensity']]).astype('<f4').tobytes()


def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='96'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    db=ROOT/'bags/navigation_20261117_134701/navigation_20261117_134701_0.db3'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as c:
        data=c.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/rslidar_points_fairy') ORDER BY timestamp LIMIT 1 OFFSET 15").fetchone()[0]
    msg=deserialize_message(data,PointCloud2)
    expected=(Path('/tmp/local_map_timeout_bench')/'parallel_0_0.out').read_bytes()
    received=[]
    rclpy.init()
    node=rclpy.create_node('preprocess_runtime_probe')
    raw=node.create_publisher(PointCloud2,'/rslidar_points_fairy',1)
    def callback(cloud):
        assert cloud.header.frame_id=='veh'
        assert packed(cloud)==expected, 'Installed output differs from offline reference'
        received.append(cloud)
    sub=node.create_subscription(PointCloud2,'/all_lidars_preprocessed_ros',callback,qos_profile_sensor_data)
    process=None
    try:
        with (OUT/'runtime_probe.log').open('w') as log:
            process=subprocess.Popen([str(ROOT/'install/lidar_preprocess/lib/lidar_preprocess/lidar_preprocess'),
                '--ros-args','-p','staticyaml_dir:='+str(ROOT/'src/slam/lidar_preprocess/config/static_params.yaml')],
                stdout=log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+8
            while not raw.get_subscription_count():
                assert process.poll() is None
                assert time.monotonic()<deadline
                rclpy.spin_once(node,timeout_sec=.05)
            for i in range(6):
                # Fresh stamps emulate the 0.1 s scan acquisition age; retain real point data.
                stamp=node.get_clock().now().nanoseconds-100000000
                msg.header.stamp.sec=stamp//10**9;msg.header.stamp.nanosec=stamp%10**9
                raw.publish(msg)
                end=time.monotonic()+2
                while len(received)<i+1 and time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.03)
                assert len(received)==i+1
                actual=received[-1].header.stamp.sec*10**9+received[-1].header.stamp.nanosec
                assert abs(actual-stamp)<1000, (actual,stamp)
                rclpy.spin_once(node,timeout_sec=.15)
            assert process.poll() is None
            result={'domain':96,'localhost_only':True,'scans_sent':6,'outputs_received':len(received),
                    'all_outputs_match_serial_and_parallel_reference':True,
                    'source_timestamp_preserved_to_PCL_microsecond_precision':True,
                    'hardware_nodes_started':False}
        text=(OUT/'runtime_probe.log').read_text()
        assert 'Preprocess timing:' in text and 'parallel=1' in text
        (OUT/'runtime_result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
    finally:
        if process is not None and process.poll() is None:
            # Test-only process termination; no vehicle nodes exist in this domain.
            process.kill();process.wait(timeout=5)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
