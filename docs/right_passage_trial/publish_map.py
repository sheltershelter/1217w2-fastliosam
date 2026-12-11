"""Publish the reviewed global costmap after verifying the incoming map."""

from array import array
from copy import deepcopy
from hashlib import sha256
from math import isclose
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


INPUT_TOPIC = '/grid_cost_map/global_occupancy_grid_map'
TRIAL_TOPIC = '/right_passage_trial/global_map'


class TrialMapPublisher(Node):
    def __init__(self):
        super().__init__('right_passage_trial_map')
        with np.load(Path(__file__).with_name('map_20261119.npz'), allow_pickle=False) as data:
            cost = data['cost']
            if cost.dtype != np.int8 or cost.ndim != 2 or np.any((cost < 0) | (cost > 100)):
                raise ValueError('Invalid reviewed occupancy grid')
            self.cost = cost
            self.resolution = float(data['resolution_m'])
            self.origin = tuple(map(float, data['origin_xy_m']))
            self.digest = str(data['reference_sha256'])
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, TRIAL_TOPIC, qos)
        self.subscription = self.create_subscription(OccupancyGrid, INPUT_TOPIC, self.on_map, qos)
        self.accepted = None

    def matches(self, msg):
        info = msg.info
        position = info.origin.position
        q = info.origin.orientation
        return (
            msg.header.frame_id == 'map'
            and (info.height, info.width) == self.cost.shape
            and isclose(info.resolution, self.resolution, abs_tol=1e-7)
            and isclose(position.x, self.origin[0], abs_tol=1e-7)
            and isclose(position.y, self.origin[1], abs_tol=1e-7)
            and isclose(position.z, 0.0, abs_tol=1e-7)
            and all(isclose(v, 0.0, abs_tol=1e-7) for v in (q.x, q.y, q.z))
            and isclose(abs(q.w), 1.0, abs_tol=1e-7)
            and sha256(bytes(msg.data)).hexdigest() == self.digest
        )

    def on_map(self, msg):
        accepted = self.matches(msg)
        if accepted:
            trial = OccupancyGrid(header=msg.header, info=msg.info)
            trial.data = array('b', self.cost.tobytes())
        else:
            trial = OccupancyGrid(header=deepcopy(msg.header))
            trial.header.frame_id = 'map'
        self.publisher.publish(trial)
        if accepted != self.accepted:
            if accepted:
                self.get_logger().info('Verified Nov 19 source grid and published the reviewed global map.')
            else:
                self.get_logger().error('Source grid differs from the reviewed Nov 19 map. Planning stays disabled.')
        self.accepted = accepted


def main():
    rclpy.init()
    node = None
    try:
        node = TrialMapPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
