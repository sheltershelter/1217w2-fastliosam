"""Exercise the terrain remediation through ROS topics in an isolated domain."""
import argparse
import math
import os
from pathlib import Path
from statistics import median

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

from phase0 import GLOBAL_GRID, LATCH, LOCAL_GRID, Replay, block_cloud, cell, cloud, costs, stamp_msg


def grid(frame, resolution, width, height, x, y):
    message = OccupancyGrid()
    message.header.frame_id = frame
    message.info.resolution = resolution
    message.info.width = width
    message.info.height = height
    message.info.origin.position.x = float(x)
    message.info.origin.position.y = float(y)
    message.info.origin.orientation.w = 1.0
    message.data = [0] * (width * height)
    return message


def obstacle_replan(replay, hard_cost):
    base_pub = replay.node.create_publisher(OccupancyGrid, GLOBAL_GRID, LATCH)
    local_pub = replay.node.create_publisher(OccupancyGrid, LOCAL_GRID, 1)
    replay.wait(lambda: base_pub.get_subscription_count() >= 2 and
                local_pub.get_subscription_count() >= 2)
    base = grid("map", 0.2, 110, 100, -5, -10)
    base.header.stamp = replay.node.get_clock().now().to_msg()
    base_pub.publish(base)
    replay.wait(lambda: replay.processed is not None)
    start = PoseStamped().pose
    start.orientation.w = 1.0
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = 12.0
    goal.pose.orientation.w = 1.0
    route = replay.plan(start, goal)
    assert route["points"] > 2, route
    old_path = replay.path
    obstacle_x = 3.1
    before = int(costs(replay.processed)[cell(replay.processed, obstacle_x, 0.1)])
    assert before < 99, before
    for _ in range(8):
        now = replay.node.get_clock().now().nanoseconds
        obstacle = grid("veh", 0.2, 50, 50, -2, -5)
        obstacle.header.stamp = stamp_msg(now)
        values = costs(obstacle)
        for y in (-0.3, -0.1, 0.1, 0.3):
            values[cell(obstacle, obstacle_x, y)] = hard_cost
        obstacle.data = values.ravel().tolist()
        replay.tf.publish(TFMessage(transforms=[replay.pose(now, start)]))
        local_pub.publish(obstacle)
        replay.settle(0.12)
    after = int(costs(replay.processed)[cell(replay.processed, obstacle_x, 0.1)])
    assert after >= 99, f"confirmed live obstacle did not reach processed map: {after}"
    assert replay.path is not old_path and replay.path.poses
    assert replay.path.header.stamp == old_path.header.stamp
    lateral = median(abs(p.pose.position.y) for p in replay.path.poses
                     if 2.5 < p.pose.position.x < 4.5)
    assert lateral > 0.3, lateral
    base.header.stamp = replay.node.get_clock().now().to_msg()
    base_pub.publish(base)
    replay.wait(lambda: replay.path is not None and not replay.path.poses)
    assert replay.path.header.stamp == old_path.header.stamp
    print(f"plain map replacement cleared the active path; live replan: cost {before} -> {after}, detour {lateral:.2f} m")


def pending_map_replacement(replay):
    points = block_cloud(0.05)
    ns = replay.node.get_clock().now().nanoseconds
    replay.set_map(cloud(points, "map", ns))
    seen = set()
    replay.node.create_subscription(OccupancyGrid, LOCAL_GRID,
        lambda msg: seen.add((msg.header.stamp.sec, msg.header.stamp.nanosec)), 8)
    replay.wait(lambda: replay.node.count_publishers(LOCAL_GRID) > 0)
    ns = replay.node.get_clock().now().nanoseconds
    replay.scan.publish(cloud(points, "veh", ns))
    replay.settle(0.02)
    replay.set_map(cloud(points, "map", ns + 1))
    replay.settle(0.15)
    assert (ns // 1_000_000_000, ns % 1_000_000_000) not in seen, "old queued scan escaped on replacement"
    replay.set_scan(cloud(points, "veh", replay.node.get_clock().now().nanoseconds))
    print("pending scan cleared at map replacement with temporal prior off; next scan delivered")


def terrain_prior(replay):
    ground_pub = replay.node.create_publisher(PointCloud2, "/all_lidars_preprocessed_ground_ros", 1)
    non_ground_pub = replay.node.create_publisher(PointCloud2, "/all_lidars_preprocessed_without_ground_ros", 1)
    replay.wait(lambda: ground_pub.get_subscription_count() and non_ground_pub.get_subscription_count())
    points = block_cloud(0.05)
    points = points[(np.abs(points[:, 0]) > 3.0) | (np.abs(points[:, 1]) > 2.5)]
    now = replay.node.get_clock().now().nanoseconds
    replay.set_map(cloud(points, "map", now))

    def scan(ground=(), non_ground=(), x=0.0, tf_delay=0.0, yaw=0.0, pitch=0.0, age=0.0):
        ns = replay.node.get_clock().now().nanoseconds - round(age * 1e9)
        pose = PoseStamped().pose
        pose.position.x = float(x)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        pose.orientation.x, pose.orientation.y = -sy * sp, cy * sp
        pose.orientation.z, pose.orientation.w = sy * cp, cy * cp
        ground = np.asarray(ground, dtype=float).reshape((-1, 3))
        non_ground = np.asarray(non_ground, dtype=float).reshape((-1, 3))
        replay.scan.publish(cloud(np.vstack((ground, non_ground)), "veh", ns))
        ground_pub.publish(cloud(ground, "veh", ns))
        non_ground_pub.publish(cloud(non_ground, "veh", ns))
        replay.settle(tf_delay)
        replay.tf.publish(TFMessage(transforms=[replay.pose(ns, pose)]))
        replay.wait(lambda: replay.local_grid is not None and replay.local_grid.header.stamp == stamp_msg(ns))

    def cost(x, y=0.15):
        return int(costs(replay.local_grid)[cell(replay.local_grid, x, y)])

    scan(tf_delay=0.05)
    assert cost(3.45) == 0, f"delayed exact TF lost supported global prior: {cost(3.45)}"
    target, pit = 1.35, 2.25
    surface = (target, 0.15, -0.1225)
    scan([surface])
    scan([surface])
    scan()
    assert cost(target) == 20 and cost(pit) == -1, (cost(target), cost(pit))
    scan([surface], [(target, 0.15, 1.0)])
    assert cost(target) == 100, cost(target)
    scan()
    assert cost(target) == 100, f"blind hard obstacle disappeared: {cost(target)}"
    replay.settle(0.55)
    scan()
    assert cost(target) == -1, cost(target)
    scan([surface])
    scan([surface])
    scan()
    assert cost(target) == 20, cost(target)
    scan(x=0.55)
    assert cost(target - 0.55) == -1, f"pose jump reused old evidence: {cost(target - 0.55)}"
    moved_surface = (target - 0.55, 0.15, -0.1225)
    scan([moved_surface], x=0.55)
    scan([moved_surface], x=0.55)
    scan(x=0.55, tf_delay=0.20)
    assert cost(target - 0.55) == -1, f"stale exact TF reused prior: {cost(target - 0.55)}"
    scan([moved_surface], x=0.55)
    scan([moved_surface], x=0.55)
    scan(x=0.55)
    assert cost(target - 0.55) == 20
    replay.set_map(cloud(points, "map", replay.node.get_clock().now().nanoseconds))
    scan(x=0.55)
    assert cost(target - 0.55) == -1, f"replaced map reused old evidence: {cost(target - 0.55)}"
    # Two points on a flat obstacle top have positive vertical spread below the dead band.
    top = [(target, 0.15, 0.50), (target + 0.02, 0.15, 0.53)]
    scan(non_ground=top, x=0.55, pitch=0.20)
    assert cost(target) == -1, ("top", cost(target))
    scan([surface], top + [(target, 0.15, 1.0)], x=0.55)
    scan(non_ground=top, x=0.55)
    assert cost(target) == 100, ("remembered hard under top", cost(target))
    # An exact but late frame may still read unexpired hard evidence.
    replay.settle(0.23)
    scan(x=0.55, age=0.21)
    assert cost(target) == 100, ("late frame", cost(target))
    # 0.36 m over ~0.23 s lies inside the motion envelope. The queried local cell
    # straddles the prior world cell after translation and yaw; its center is outside it.
    scan(x=0.91, yaw=0.10)
    assert cost(target-0.06) == 100, ("partial overlap", cost(target-0.06))
    print("temporal prior: delayed TF, two scans, pit, blind hard obstacle, expiry, jump, late input, flat obstacle top, moving footprint and map replacement passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("overlay", "params", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--case", choices=("replan", "prior", "queue"), default="replan")
    parser.add_argument("--hard-cost", type=int, choices=(99, 100), default=100)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    params = yaml.safe_load(args.params.read_text())
    if args.case == "replan":
        params["/global_planning"]["ros__parameters"]["enable_global_obstacle_replan"] = True
    elif args.case == "prior":
        params["/grid_cost_map"]["ros__parameters"].update(
            enable_temporal_ground_prior=True, temporal_ground_window_sec=0.5)
    profile = args.out / "remediation_test.yaml"
    profile.write_text(yaml.safe_dump(params, sort_keys=False))
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    rclpy.init(args=[])
    try:
        with Replay(args.overlay, profile, args.out, args.case, False).launch() as replay:
            if args.case == "replan":
                obstacle_replan(replay, args.hard_cost)
            elif args.case == "queue":
                pending_map_replacement(replay)
            else:
                terrain_prior(replay)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
