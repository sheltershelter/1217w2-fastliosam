"""Exercise the production local planner and tracker with known obstacle visibility."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from replay import BRAKE, COMMAND, METRICS, NSEC, PATH, PROCESSED, RAW_MAP, stop_process

LOCAL = "/grid_cost_map/local_occupancy_grid_map"
GRID = "/grid_cost_map/local_grid_map"
GOAL = "/move_base_simple/goal"
WHEEL = "/chassis/measured_twist"
ODOM = "/odom_by_imu_gnss"
POSE = "/ndt_out/ndt_pose"
RES = 0.10
WIDTH = 160
ORIGIN = -8.0
EPOCH = 1796628111 * NSEC


def stamp(header, ns, frame):
    header.stamp.sec, header.stamp.nanosec = divmod(ns, NSEC)
    header.frame_id = frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--domain", required=True, type=int)
    parser.add_argument("--case", choices=("local-resume", "global-expiry"), default="local-resume")
    args = parser.parse_args()
    if not 100 <= args.domain <= 231:
        parser.error("select an isolated ROS domain from 100 to 231")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1")
    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("recovery_fixture")
    reliable = QoSProfile(depth=10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    best = QoSProfile(depth=15, reliability=ReliabilityPolicy.BEST_EFFORT)

    def publisher(topic, kind, qos=reliable):
        cls = get_message(kind)
        return node.create_publisher(cls, topic, qos), cls

    clock, Clock = publisher("/clock", "rosgraph_msgs/msg/Clock")
    tf, TF = publisher("/tf", "tf2_msgs/msg/TFMessage")
    Transform = get_message("geometry_msgs/msg/TransformStamped")
    route, PathMsg = publisher(PATH, "nav_msgs/msg/Path", latched)
    goal_pub, Pose = publisher(GOAL, "geometry_msgs/msg/PoseStamped")
    ndt, _ = publisher(POSE, "geometry_msgs/msg/PoseStamped")
    odom, Odom = publisher(ODOM, "nav_msgs/msg/Odometry")
    wheel, Twist = publisher(WHEEL, "geometry_msgs/msg/TwistStamped")
    grid, Grid = publisher(LOCAL, "nav_msgs/msg/OccupancyGrid")
    base, _ = publisher(RAW_MAP, "nav_msgs/msg/OccupancyGrid", latched)
    ground, Ground = publisher(GRID, "grid_map_msgs/msg/GridMap")
    Array = get_message("std_msgs/msg/Float32MultiArray")
    Dim = get_message("std_msgs/msg/MultiArrayDimension")

    records = []
    latest_command = [0.0, 0.0]
    braking = [True]
    global_paths = []
    global_maps = []
    sim_time = 0.0

    def record(msg):
        item = json.loads(msg.data)
        item["t"] = (item["stamp_ns"] - EPOCH) / NSEC
        records.append(item)

    node.create_subscription(get_message("std_msgs/msg/String"), METRICS, record, best)
    node.create_subscription(get_message("geometry_msgs/msg/Twist"), COMMAND,
        lambda msg: latest_command.__setitem__(slice(None), [msg.linear.x, msg.angular.z]), reliable)
    node.create_subscription(get_message("std_msgs/msg/Bool"), BRAKE,
        lambda msg: braking.__setitem__(0, msg.data), reliable)
    node.create_subscription(PathMsg, PATH,
        lambda msg: global_paths.append((sim_time, len(msg.poses))), reliable)
    node.create_subscription(Grid, PROCESSED,
        lambda msg: global_maps.append((sim_time, np.count_nonzero(np.asarray(msg.data) == 100))), reliable)

    def send_pose(ns, x, speed):
        pose = Pose()
        stamp(pose.header, ns, "map")
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        transform = Transform(header=pose.header, child_frame_id="veh")
        transform.transform.translation.x = x
        transform.transform.rotation = pose.pose.orientation
        tf.publish(TF(transforms=[transform]))
        twist = Twist()
        stamp(twist.header, ns, "base_link")
        twist.twist.linear.x = speed
        wheel.publish(twist)
        ndt.publish(pose)
        state = Odom(header=pose.header, child_frame_id="veh")
        state.pose.pose = pose.pose
        state.twist.twist = twist.twist
        odom.publish(state)

    def send_grid(ns, obstacle, has_ground, wall=False):
        msg = Grid()
        stamp(msg.header, ns, "veh")
        msg.info.resolution, msg.info.width, msg.info.height = RES, WIDTH, WIDTH
        origin = msg.info.origin
        origin.position.x = origin.position.y = ORIGIN
        origin.orientation.w = 1.0
        data = np.zeros((WIDTH, WIDTH), dtype=np.int8)
        if wall:
            first_row = math.floor((-1.13 - ORIGIN) / RES)
            last_row = math.floor((1.13 - ORIGIN) / RES)
            first_col = math.floor((2.25 - ORIGIN) / RES)
            data[first_row:last_row + 1, first_col:first_col + 3] = 100
        if obstacle is not None:
            x, y = obstacle
            data[math.floor((y - ORIGIN) / RES), math.floor((x - ORIGIN) / RES)] = 100
        msg.data = data.ravel().tolist()
        evidence = Ground(header=msg.header, layers=["elevation_low"])
        evidence.info.resolution = RES
        evidence.info.length_x = evidence.info.length_y = RES * WIDTH
        evidence.info.pose.orientation.w = 1.0
        layer = Array()
        layer.layout.dim = [Dim(label="column_index", size=WIDTH, stride=WIDTH * WIDTH),
                            Dim(label="row_index", size=WIDTH, stride=WIDTH)]
        layer.data = [0.0 if has_ground else float("nan")] * WIDTH * WIDTH
        evidence.data = [layer]
        ground.publish(evidence)
        grid.publish(msg)

    def send_base():
        msg = Grid()
        stamp(msg.header, EPOCH, "map")
        msg.info.resolution = 0.20
        msg.info.width, msg.info.height = 140, 75
        msg.info.origin.position.x, msg.info.origin.position.y = -8.0, -7.5
        msg.info.origin.orientation.w = 1.0
        costs = np.zeros((msg.info.height, msg.info.width), dtype=np.int8)
        y = msg.info.origin.position.y + (np.arange(msg.info.height) + 0.5) * msg.info.resolution
        costs[np.abs(y) >= 1.2, :] = 100
        msg.data = costs.ravel().tolist()
        base.publish(msg)

    def job():
        target = Pose()
        stamp(target.header, EPOCH + 350_000_000, "map")
        target.pose.position.x = 12.0
        target.pose.orientation.w = 1.0
        path = PathMsg(header=target.header)
        for x in range(13):
            point = Pose(header=target.header)
            point.pose.position.x = float(x)
            point.pose.orientation.w = 1.0
            path.poses.append(point)
        goal_pub.publish(target)
        if args.case == "local-resume":
            route.publish(path)

    try:
        with ExitStack() as stack:
            children = []
            programs = [("local_planning", "local_planning"), ("tracking", "main_path_follow")]
            if args.case == "global-expiry":
                programs.append(("global_planning", "global_planning"))
            for package, name in programs:
                program = args.install / package / "lib" / package / name
                log = stack.enter_context((args.out / (package + ".log")).open("w"))
                switches = (
                    ["-p", "enable_global_obstacle_replan:=true", "-p", "info_flag:=false"]
                    if package == "global_planning" else []
                )
                child = subprocess.Popen([str(program), "--ros-args", "--params-file", str(args.params), *switches,
                    "-p", "use_sim_time:=true", "-r", f"/cmd_vel:={COMMAND}", "-r", f"/brake:={BRAKE}"],
                    stdout=log, stderr=subprocess.STDOUT)
                stack.callback(stop_process, child)
                children.append(child)
            deadline = time.monotonic() + 8
            while (route.get_subscription_count() < 2 or
                   goal_pub.get_subscription_count() < len(programs) - 1 or
                   ground.get_subscription_count() < len(programs) - 1 or
                   (args.case == "global-expiry" and not base.get_subscription_count())):
                if time.monotonic() > deadline or any(c.poll() is not None for c in children):
                    raise RuntimeError("Synthetic fixture did not discover planner and tracker")
                rclpy.spin_once(node, timeout_sec=0.02)

            start = time.monotonic()
            x = speed = 0.0
            ticks = 571 if args.case == "local-resume" else 901
            for tick in range(ticks):
                seconds = tick * 0.02
                sim_time = seconds
                ns = EPOCH + tick * 20_000_000
                msg = Clock()
                msg.clock.sec, msg.clock.nanosec = divmod(ns, NSEC)
                clock.publish(msg)
                if args.case == "global-expiry":
                    if tick == 1:
                        send_base()
                elif seconds >= 9.9:
                    request = 0.0 if braking[0] else latest_command[0]
                    speed += min(0.01, max(-0.04, request - speed))
                    x += speed * 0.02
                elif 6.0 <= seconds < 7.0:
                    speed = 0.12
                else:
                    speed = 0.0
                send_pose(ns, x, speed)
                if tick in (20, 25):
                    job()
                if tick % 5 == 0:
                    if args.case == "global-expiry":
                        send_grid(ns, None, not 4.0 <= seconds < 6.0,
                                  wall=2.0 <= seconds < 4.0)
                    elif 3.0 <= seconds < 4.0 or 8.0 <= seconds < 8.4:
                        obstacle = (0.45, 0.15)
                    elif 1.2 <= seconds < 1.4:
                        obstacle = (1.35, 0.95)
                    else:
                        obstacle = None
                    if args.case == "local-resume":
                        send_grid(ns, obstacle, not 4.0 <= seconds < 6.0)
                while time.monotonic() < start + seconds + 0.02:
                    rclpy.spin_once(node, timeout_sec=0.001)
    finally:
        (args.out / "synthetic_trace.json").write_text(json.dumps(
            dict(metrics=records, global_paths=global_paths, global_maps=global_maps)))
        node.destroy_node()
        rclpy.shutdown()

    if args.case == "global-expiry":
        valid = [(t, count) for t, count in global_paths if count]
        blocked = [t for t, count in global_paths if t >= 2 and not count]
        assert valid and valid[0][0] < 2, "synthetic corridor never acquired an initial route"
        assert len(blocked) == 1, f"stationary retry published {len(blocked)} empty paths"
        assert max(count for _, count in global_maps) > global_maps[0][1], "overlay was not applied"
        assert not any(2.5 < t < 15.7 for t, _ in valid), "route reopened before verification and expiry"
        assert any(15.7 <= t <= 18 for t, _ in valid), "same goal failed to replan after evidence of clearance"
        print(json.dumps({"stationary_empty_paths": len(blocked), "same_goal_replan": valid[-1][0]}))
        return

    def samples(lo, hi):
        return [r for r in records if lo <= r["t"] <= hi]

    assert any(r["state"] == "TRACKING" for r in samples(0.7, 1.2)), "fixture never tracked the goal"
    side = samples(1.45, 2.25)
    assert side and all(abs(r["obstacle_speed_limit_mps"] - 0.40) < 1e-6 for r in side), "side hold released early"
    locked = samples(3.4, 9.85)
    assert locked and all(r["brake"] for r in locked), "released with occupation, missing evidence, or moving wheels"
    resumed = next(r for r in samples(9.85, 11.2) if r["state"] == "TRACKING")
    assert resumed["goal_stamp_ns"] == EPOCH + 350_000_000
    assert resumed["t"] >= 9.90 and resumed["command_linear_mps"] <= 0.40
    print(json.dumps({"side_limit": 0.40, "same_goal_restart": resumed["t"],
                      "first_restart_command": resumed["command_linear_mps"]}))


if __name__ == "__main__":
    main()
