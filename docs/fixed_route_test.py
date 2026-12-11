#!/usr/bin/env python3
"""Record a route from accepted NDT poses, then follow and score the saved route."""

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import statistics
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from tracking_closed_loop import p95, path_error


RECORD_SPACING_M = 0.25
MAX_POSE_INTERVAL_SEC = 1.5


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def lookup_vehicle_pose(buffer):
    try:
        transform = buffer.lookup_transform("map", "veh", Time())
    except TransformException:
        return None
    stamp = Time.from_msg(transform.header.stamp).nanoseconds
    position, q = transform.transform.translation, transform.transform.rotation
    return stamp, position.x, position.y, yaw_of(q)


def validate_route(points, max_gap):
    gaps = [math.dist(a, b) for a, b in zip(points, points[1:])]
    index, largest = max(enumerate(gaps, start=1), key=lambda item: item[1])
    if largest > max_gap:
        raise ValueError(f"route gap {largest:.2f} m between points {index} and {index + 1} "
                         f"exceeds {max_gap:.2f} m")
    return gaps


def record_route(node, path, max_gap):
    if path.exists():
        raise FileExistsError(f"choose a new route file: {path}")

    points = []
    last_pose = None
    last_receipt = None
    max_pose_interval = 0.0

    def capture(message):
        nonlocal last_pose, last_receipt, max_pose_interval
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age = (node.get_clock().now().nanoseconds - stamp) / 1e9
        x, y = message.pose.position.x, message.pose.position.y
        if (message.header.frame_id.lstrip("/") != "map" or not -0.1 <= age <= MAX_POSE_INTERVAL_SEC
                or not all(map(math.isfinite, (x, y)))):
            return
        if last_pose is not None:
            interval = (stamp - last_pose[2]) / 1e9
            if interval <= 0:
                return
            if interval > MAX_POSE_INTERVAL_SEC:
                raise RuntimeError(f"recording interrupted by a {interval:.2f} s NDT pose gap")
            jump = math.dist(last_pose[:2], (x, y))
            if jump > max_gap:
                raise RuntimeError(f"recording interrupted by a {jump:.2f} m jump between NDT poses")
            max_pose_interval = max(max_pose_interval, interval)
        else:
            yaw = yaw_of(message.pose.orientation)
            print(f"Recording from x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f} deg. "
                  "Drive now and press Ctrl+C after stopping.", flush=True)
        last_pose = x, y, stamp
        last_receipt = time.monotonic()
        if not points or math.dist(points[-1][:2], (x, y)) >= RECORD_SPACING_M:
            points.append(last_pose)

    def check_pose_input():
        if last_receipt is not None and time.monotonic() - last_receipt > MAX_POSE_INTERVAL_SEC:
            raise RuntimeError(f"recording interrupted: no fresh NDT pose for {MAX_POSE_INTERVAL_SEC:.1f} s")

    print("Waiting for accepted map poses on /ndt_out/ndt_pose", flush=True)
    subscription = node.create_subscription(PoseStamped, "/ndt_out/ndt_pose", capture, 10)
    timer = node.create_timer(0.05, check_pose_input)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        check_pose_input()
    finally:
        node.destroy_timer(timer)
        node.destroy_subscription(subscription)

    if points and math.dist(points[-1][:2], last_pose[:2]) >= 0.05:
        points.append(last_pose)
    if len(points) < 2:
        raise RuntimeError("no route recorded; check NDT poses and vehicle movement")
    segments = validate_route([point[:2] for point in points], max_gap)
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("x", "y", "pose_stamp_ns"))
        writer.writerows(points)
    print(f"Saved {len(points)} points, {sum(segments):.2f} m: {path.resolve()}")
    print(f"Largest waypoint gap: {max(segments):.2f} m; largest NDT pose interval: {max_pose_interval:.2f} s")


def read_route(path):
    points = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if not rows.fieldnames or not {"x", "y"}.issubset(rows.fieldnames):
            raise ValueError("route CSV needs an x,y header (map coordinates in metres)")
        for row in rows:
            try:
                point = float(row["x"]), float(row["y"])
                if not all(map(math.isfinite, point)):
                    raise ValueError
            except (TypeError, ValueError) as error:
                raise ValueError(f"invalid route point on line {rows.line_num}") from error
            if not points or math.dist(points[-1], point) > 1e-4:
                points.append(point)
    if len(points) < 2:
        raise ValueError("the route needs at least two distinct points")
    return points


class RouteRun:
    def __init__(self, node, points, records):
        self.node = node
        self.points = points
        self.records = records
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.goal_pub = node.create_publisher(PoseStamped, "/fixed_route/goal", 10)
        self.path_pub = node.create_publisher(RosPath, "/fixed_route/path", 10)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_sub = node.create_subscription(String, "/tracking/state", self.on_state, state_qos)
        self.state = ""
        self.started = False
        self.cancelling = False
        self.blocks = 0
        self.route = None
        self.path_timer = None
        self.last_stamp = 0
        self.errors = []
        self.headings = []
        self.goal_distance = math.nan

    def on_state(self, message):
        state = message.data
        if self.route is not None:
            if not self.started and state.startswith("TRACKING:"):
                self.started = True
                print("TRACKING", flush=True)
            if (self.started and not self.cancelling and state.startswith("BLOCKED:")
                    and not self.state.startswith("BLOCKED:")):
                self.blocks += 1
                print(state, flush=True)
        self.state = state

    def send(self):
        deadline = time.monotonic() + 5.0
        while not (self.goal_pub.get_subscription_count() and self.path_pub.get_subscription_count()
                   and self.state and not self.state.startswith("TRACKING:")
                   and self.buffer.can_transform("map", "veh", Time())):
            if time.monotonic() >= deadline:
                raise RuntimeError(f"need a controller subscribed to /fixed_route/{{goal,path}} and map -> veh TF; "
                                   f"status={self.state or 'unavailable'}")
            rclpy.spin_once(self.node, timeout_sec=0.05)

        route = RosPath()
        route.header.frame_id = "map"
        route.header.stamp = self.node.get_clock().now().to_msg()
        for x, y in self.points:
            pose = PoseStamped(header=route.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            route.poses.append(pose)
        self.route = route
        self.goal_pub.publish(route.poses[-1])
        self.publish_path()
        self.path_timer = self.node.create_timer(0.1, self.publish_path)
        self.node.create_timer(0.05, self.sample)
        print(f"Sent fixed route with {len(self.points)} points in map", flush=True)

    def publish_path(self):
        self.path_pub.publish(self.route)

    def sample(self):
        pose = lookup_vehicle_pose(self.buffer)
        if pose is None:
            return
        stamp, x, y, yaw = pose
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        error, heading = path_error(self.points, x, y, yaw)
        self.goal_distance = math.dist((x, y), self.points[-1])
        self.records.writerow((stamp, x, y, math.degrees(yaw), error, heading,
                               self.goal_distance, self.state))
        if self.state.startswith("TRACKING:"):
            self.errors.append(error)
            self.headings.append(heading)

    def run(self):
        self.send()
        deadline = time.monotonic() + 8.0
        while not (self.started and self.state.startswith("REACHED:")):
            if not self.started and time.monotonic() >= deadline:
                raise RuntimeError(f"tracking did not start; status={self.state}")
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.sample()

    def cancel(self):
        if self.route is not None and not self.state.startswith("REACHED:"):
            self.cancelling = True
            if self.path_timer is not None:
                self.path_timer.cancel()
            empty_path = RosPath(header=self.route.header)
            for _ in range(4):
                self.path_pub.publish(empty_path)
                deadline = time.monotonic() + 0.05
                while time.monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=max(0.0, deadline - time.monotonic()))

    def report(self):
        print(f"Status: {self.state or 'unavailable'}; BLOCKED events during run: {self.blocks}")
        if self.errors:
            rms = math.sqrt(statistics.fmean(error * error for error in self.errors))
            print(f"Lateral RMS/P95/max: {rms:.3f}/{p95(self.errors):.3f}/{max(self.errors):.3f} m")
            print(f"Heading P95: {p95(self.headings):.1f} deg; latest goal distance: {self.goal_distance:.3f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record", action="store_true", help="record live poses until Ctrl+C")
    parser.add_argument("--max-waypoint-gap", type=float, default=1.0,
                        help="maximum distance between waypoints in metres (default: 1.0)")
    parser.add_argument("route", type=Path, help="CSV with x,y columns in map coordinates")
    args = parser.parse_args()
    if not math.isfinite(args.max_waypoint_gap) or args.max_waypoint_gap < RECORD_SPACING_M:
        parser.error(f"--max-waypoint-gap must be finite and at least {RECORD_SPACING_M:.2f} m")
    if not args.record:
        try:
            points = read_route(args.route)
            validate_route(points, args.max_waypoint_gap)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("fixed_route_recorder" if args.record else "fixed_route_test")
    try:
        if args.record:
            record_route(node, args.route, args.max_waypoint_gap)
            return 0

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        output = args.route.with_name(f"{args.route.stem}_tracking_{stamp}.csv")
        with output.open("x", encoding="utf-8", newline="") as stream:
            records = csv.writer(stream)
            records.writerow(("tf_stamp_ns", "x_m", "y_m", "yaw_deg", "lateral_error_m",
                              "heading_error_deg", "goal_distance_m", "tracking_state"))
            run = RouteRun(node, points, records)
            try:
                run.run()
            finally:
                run.cancel()
                run.report()
                print(f"Samples: {output.resolve()}")
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        print(error)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
