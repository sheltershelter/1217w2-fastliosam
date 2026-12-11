"""Reproduce subscription behavior without drivers or production node changes."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ['ROS_DOMAIN_ID'] = '89'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import numpy as np
import rclpy
from nav_msgs.msg import Odometry

OUT = Path(__file__).resolve().parent
BINARY = Path('/tmp/odometry_delivery_probe/consumer')
CASES = [('reliable_recreate_10', 'recreate', 'reliable', 10),
         ('reliable_reuse_20', 'reuse', 'reliable', 20),
         ('best_effort_recreate_10', 'recreate', 'best_effort', 10),
         ('recorder_continuous', 'continuous', 'recorder', 0)]


def main():
    procs = []
    rclpy.init()
    node = rclpy.create_node('delivery_probe_publisher')
    pub = node.create_publisher(Odometry, '/delivery_probe/odometry', 10)
    try:
        for label, mode, reliability, hz in CASES:
            proc = subprocess.Popen([str(BINARY), label, mode, reliability, str(hz),
                                     str(OUT / (label + '.csv'))], stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL, start_new_session=True)
            procs.append(proc)
        deadline = time.monotonic() + 10
        while pub.get_subscription_count() < len(CASES) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        assert pub.get_subscription_count() == len(CASES), 'Subscribers did not discover publisher'
        seq = 0
        begin = time.monotonic()
        tick = begin
        while time.monotonic() < begin + 8:
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'delivery_probe_frame'
            msg.pose.pose.position.x = float(seq)
            msg.pose.pose.orientation.w = 1.
            pub.publish(msg)
            seq += 1
            tick += .01
            time.sleep(max(0, tick - time.monotonic()))
        time.sleep(.3)
    finally:
        for proc in procs:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        node.destroy_node()
        rclpy.shutdown()
    results = {'domain': 89, 'localhost_only': True, 'publisher_rate_hz': 100,
               'published': seq, 'duration_sec': 8, 'subscribers': {}}
    for label, *_ in CASES:
        rows = list(csv.DictReader((OUT / (label + '.csv')).open()))
        ages = [float(x['age']) for x in rows]
        gaps = np.diff([float(x['receipt']) for x in rows])
        results['subscribers'][label] = {'count': len(rows),
            'age_sec': dict(zip(['median', 'p95', 'max'], np.quantile(ages, [.5, .95, 1]).tolist())),
            'max_callback_gap_sec': float(max(gaps)),
            'callback_ages_above_0_5_sec': sum(x > .5 for x in ages)}
    (OUT / 'baseline_result.json').write_text(json.dumps(results, indent=2) + '\n')
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
