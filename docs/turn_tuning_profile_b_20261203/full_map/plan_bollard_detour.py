#!/usr/bin/env python3
"""Build a TSHAstar reference on the PCD-derived map with the recorded bollard marked occupied."""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_msgs.msg import TFMessage

from run_full_map import MapTerrain, WORKSPACE, PARAMS, child, input_data, world_points

GLOBAL_PLANNER = WORKSPACE / 'install/global_planning/lib/global_planning/global_planning'


def plan(terrain, start, end, goal_yaw, bollard, output, margin):
    node = terrain.node
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid_pub = node.create_publisher(OccupancyGrid, '/offline/marked_global_grid', latched)
    goal_pub = node.create_publisher(PoseStamped, '/offline/global_goal', 10)
    tf_pub = node.create_publisher(TFMessage, '/offline/global_tf', 10)
    processed = []
    paths = []
    node.create_subscription(OccupancyGrid, '/offline/processed_global', processed.append, latched)
    node.create_subscription(RosPath, '/offline/global_reference', paths.append, latched)

    marked = deepcopy(terrain.global_grid)
    info = marked.info
    grid = np.array(marked.data, dtype=np.int8).reshape(info.height, info.width)
    corner = np.array([info.origin.position.x, info.origin.position.y])
    minimum, maximum = bollard.min(axis=0) - margin, bollard.max(axis=0) + margin
    smallest = (minimum-corner)/info.resolution
    largest = (maximum-corner)/info.resolution
    x0,y0 = np.floor(smallest).astype(int)
    x1,y1 = np.floor(largest).astype(int) + 1
    assert 0 <= x0 < x1 <= info.width and 0 <= y0 < y1 <= info.height
    grid[y0:y1, x0:x1] = 100
    marked.data = grid.ravel().tolist()
    started = time.monotonic()
    with child(str(GLOBAL_PLANNER), '--ros-args', '--params-file', str(PARAMS),
               '-p', 'input_map_topic:=/offline/marked_global_grid',
               '-p', 'input_goal_topic:=/offline/global_goal',
               '-p', 'output_processed_map_topic:=/offline/processed_global',
               '-p', 'output_path_topic:=/offline/global_reference',
               '-r', '/tf:=/offline/global_tf', '-r', '/tf_static:=/offline/global_tf_static',
               log=output / 'global_planner.log') as proc:
        def advance_until(predicate, timeout=12.):
            deadline = time.monotonic() + timeout
            while not predicate():
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f'Global planner failed after {time.monotonic()-started:.1f}s; see its log')
                rclpy.spin_once(node, timeout_sec=.03)
        advance_until(lambda: grid_pub.get_subscription_count() and tf_pub.get_subscription_count()
                      and goal_pub.get_subscription_count())
        grid_pub.publish(marked)
        advance_until(lambda: bool(processed))
        tf = TransformStamped()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'veh'
        tf.transform.translation.x, tf.transform.translation.y = map(float,start[:2])
        tf.transform.rotation.z = math.sin(start[2]/2)
        tf.transform.rotation.w = math.cos(start[2]/2)
        for _ in range(7):
            tf.header.stamp = node.get_clock().now().to_msg()
            tf_pub.publish(TFMessage(transforms=[tf]))
            rclpy.spin_once(node, timeout_sec=.04)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = end
        goal.pose.orientation.z = math.sin(goal_yaw/2)
        goal.pose.orientation.w = math.cos(goal_yaw/2)
        goal_pub.publish(goal)
        advance_until(lambda: any(len(path.poses)>2 for path in paths))
        route = next(path for path in reversed(paths) if len(path.poses)>2)
    return dict(route=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in route.poses],
                marked_bollard_bounds=[minimum.tolist(),maximum.tolist()], added_margin_m=margin,
                start_pose=start.tolist(), goal=end, goal_yaw_rad=goal_yaw)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--start', choices=('recorded','aligned'), required=True)
    cli.add_argument('--output', type=Path, required=True)
    cli.add_argument('--domain', type=int, required=True)
    cli.add_argument('--margin', type=float, default=.30)
    args = cli.parse_args()
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain), RCUTILS_LOGGING_USE_STDOUT='0')
    args.output.mkdir(parents=True, exist_ok=True)
    start, original_route, end, bollard, _ = input_data('turn4',args.start)
    dx, dy = original_route[-1,:2] - original_route[-4,:2]
    rclpy.init(args=[])
    try:
        with MapTerrain(world_points(),args.output) as terrain:
            result = plan(terrain,start,end,math.atan2(dy,dx),bollard,args.output,args.margin)
    finally:
        rclpy.try_shutdown()
    (args.output/'replanned_reference.json').write_text(json.dumps(result,indent=2)+'\n')
    print('TSHAstar path:',len(result['route']),'points',flush=True)


if __name__ == '__main__':
    main()
