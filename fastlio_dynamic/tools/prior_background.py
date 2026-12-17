from pathlib import Path
import sys

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

pcd = Path(sys.argv[1])
with pcd.open('rb') as stream:
    header = []
    for line in stream:
        header.append(line.strip())
        if line.startswith(b'DATA '):
            break
    if b'DATA binary' not in header or b'FIELDS x y z intensity' not in header:
        raise ValueError('Unexpected global.pcd format')
    points = np.fromfile(stream, '<f4').reshape(-1, 4)
# Sampling affects only the RViz background. The estimator loads the full prior.bin.
stride = int(sys.argv[2]) if len(sys.argv)>2 else 5
xyz = np.ascontiguousarray(points[::stride, :3])
rclpy.init(args=[])
node = rclpy.create_node('prior_background')
pub = node.create_publisher(PointCloud2, '/prior_background', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
msg = PointCloud2()
msg.header.frame_id = 'map'
msg.height, msg.width = 1, len(xyz)
msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1) for i,name in enumerate(('x','y','z'))]
msg.point_step, msg.row_step = 12, 12*len(xyz)
msg.data.frombytes(xyz.tobytes())
pub.publish(msg)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
