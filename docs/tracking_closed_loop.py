#!/usr/bin/env python3
"""Run the installed path_follow with a local differential-drive model."""

import argparse
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import tempfile
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage


ROOT = Path(__file__).resolve().parents[1]
EXECUTABLE = ROOT / "install/tracking/lib/tracking/main_path_follow"
PARAMS = ROOT / "src/common/config/scout_mini_navigation_trial.yaml"
CASES = ("straight", "offset", "left", "right", "faults")


def reference(case):
    if case in ("left", "right"):
        sign = 1 if case == "left" else -1
        angles = (i * 0.025 for i in range(51))
        return [(4 * math.sin(a), sign * 4 * (1 - math.cos(a))) for a in angles]
    return [(i * 0.1, 0.0) for i in range(51)]


def path_error(points, x, y, yaw):
    best_distance, best_heading = math.inf, 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        fraction = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
        distance = math.hypot(x - ax - fraction * dx, y - ay - fraction * dy)
        if distance < best_distance:
            best_distance = distance
            best_heading = math.atan2(dy, dx) - yaw
    heading_error = math.degrees(abs(math.atan2(math.sin(best_heading), math.cos(best_heading))))
    return best_distance, heading_error


def p95(samples):
    return sorted(samples)[math.ceil(0.95 * len(samples)) - 1]


class Trial:
    def __init__(self, node, case, process, params):
        self.node = node
        self.process = process
        self.params = params
        self.points = reference(case)
        self.x = 0.0
        self.y = 0.25 if case == "offset" else 0.0
        self.yaw = math.radians(10) if case == "offset" else 0.0
        self.cmd = Twist()
        self.brake = True
        self.state = ""
        self.path = None
        self.send_odom = self.send_path = self.send_pose = self.send_tf = True
        self.last_tick = time.monotonic()
        self.next_path = self.last_tick
        self.samples = []
        self.subscriptions = []
        for topic, msg_type, field, decode in (
            ("cmd", Twist, "cmd", lambda msg: msg),
            ("brake", Bool, "brake", lambda msg: msg.data),
            ("state", String, "state", lambda msg: msg.data),
        ):
            self.subscriptions.append(node.create_subscription(
                msg_type, topic, lambda msg, name=field, convert=decode: setattr(self, name, convert(msg)), 10))
        self.odom_pub = node.create_publisher(Odometry, "odom", 10)
        self.pose_pub = node.create_publisher(PoseStamped, "pose", 10)
        self.tf_pub = node.create_publisher(TFMessage, "tf", 10)
        self.goal_pub = node.create_publisher(PoseStamped, "goal", 10)
        self.path_pub = node.create_publisher(RosPath, "path", 10)

    def start(self):
        self.wait(lambda: self.stopped("WAITING") and self.goal_pub.get_subscription_count(), 5.0)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = self.points[-1]
        goal.pose.orientation.w = 1.0
        self.path = RosPath(header=goal.header)
        for x, y in self.points:
            pose = PoseStamped(header=goal.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            self.path.poses.append(pose)
        self.goal_pub.publish(goal)
        self.wait(self.moving, 3.0)
        self.samples.clear()  # Score the run from the first nonzero motion command.

    def stopped(self, state):
        return self.state.startswith(state) and self.brake and self.cmd.linear.x == self.cmd.angular.z == 0.0

    def moving(self):
        return self.state.startswith("TRACKING") and not self.brake and self.cmd.linear.x > 0.0

    def tick(self):
        if self.process.poll() is not None:
            raise RuntimeError(f"path_follow exited ({self.process.returncode})")
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        v, w = (0.0, 0.0) if self.brake else (self.cmd.linear.x, self.cmd.angular.z)
        self.x += v * math.cos(self.yaw + w * dt / 2) * dt
        self.y += v * math.sin(self.yaw + w * dt / 2) * dt
        self.yaw += w * dt
        stamp = self.node.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, "map"
        pose.pose.position.x, pose.pose.position.y = self.x, self.y
        pose.pose.orientation.z = math.sin(self.yaw / 2)
        pose.pose.orientation.w = math.cos(self.yaw / 2)
        if self.send_tf:
            transform = TransformStamped(header=pose.header, child_frame_id="veh")
            transform.transform.translation.x, transform.transform.translation.y = self.x, self.y
            transform.transform.rotation = pose.pose.orientation
            self.tf_pub.publish(TFMessage(transforms=[transform]))
        if self.send_pose:
            self.pose_pub.publish(pose)
        if self.send_odom:
            odom = Odometry(header=pose.header, child_frame_id="veh")
            odom.pose.pose = pose.pose
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
            self.odom_pub.publish(odom)
        if self.send_path and self.path is not None and now >= self.next_path:
            self.path_pub.publish(self.path)
            self.next_path = now + 0.1
        if self.path is not None:
            error, heading = path_error(self.points, self.x, self.y, self.yaw)
            self.samples.append((error, heading, self.state, self.cmd.linear.x, self.cmd.angular.z))

    def wait(self, condition, timeout):
        begin = time.monotonic()
        while time.monotonic() - begin < timeout:
            self.tick()
            until = time.monotonic() + 0.025
            while time.monotonic() < until:
                rclpy.spin_once(self.node, timeout_sec=max(0.0, until - time.monotonic()))
            if condition():
                return time.monotonic() - begin
        raise RuntimeError(f"{timeout:.1f} s timeout, last state={self.state!r}, pose=({self.x:.2f}, {self.y:.2f})")

    def check_faults(self):
        for field, label, timeout_key, reason in (
            ("send_odom", "odometry loss", "odom_timeout_sec", "odometry is stale"),
            ("send_tf", "TF loss", "tf_timeout_sec", "map -> veh TF is stale"),
            ("send_pose", "NDT pose loss", "localization_timeout_sec", "NDT pose is stale"),
            ("send_path", "path timeout", "path_timeout_sec", "trajectory missing or stale"),
        ):
            setattr(self, field, False)
            delay = self.wait(lambda: self.stopped(f"BLOCKED: {reason}"), self.params[timeout_key] + 0.35)
            print(f"  {label}: zero command and brake=true in {delay:.3f} s ({self.state})", flush=True)
            setattr(self, field, True)
            self.wait(self.moving, 1.0)
        self.send_path = False
        self.path_pub.publish(RosPath(header=self.path.header))
        delay = self.wait(lambda: self.stopped("BLOCKED: trajectory missing or stale"), 0.4)
        print(f"  empty path: zero command and brake=true in {delay:.3f} s ({self.state})", flush=True)
        self.send_path = True
        self.wait(self.moving, 1.0)
        print("  all five cases resumed after fresh inputs returned", flush=True)

    def check_tracking(self, speed):
        elapsed = self.wait(lambda: self.stopped("REACHED"), 15.0 + 8.0 / speed)
        errors = [sample[0] for sample in self.samples]
        headings = [sample[1] for sample in self.samples]
        blocked = sum(sample[2].startswith("BLOCKED") for sample in self.samples)
        peak_v = max(sample[3] for sample in self.samples)
        peak_w = max(abs(sample[4]) for sample in self.samples)
        goal_distance = math.hypot(self.x - self.points[-1][0], self.y - self.points[-1][1])
        print(f"  REACHED in {elapsed:.1f} s after first movement, goal distance {goal_distance:.3f} m\n"
              f"  lateral RMS/P95/max/final {statistics.fmean(e*e for e in errors)**0.5:.3f}/"
              f"{p95(errors):.3f}/{max(errors):.3f}/{errors[-1]:.3f} m, heading P95 {p95(headings):.1f} deg\n"
              f"  peak v={peak_v:.3f} m/s, peak |w|={peak_w:.3f} rad/s, BLOCKED samples={blocked}", flush=True)
        if (blocked or peak_v > speed + 1e-6 or peak_w > self.params["Angular_max"] + 1e-6
                or goal_distance > self.params["d_stop"] + 0.02):
            raise RuntimeError("unexpected blocking, command limit, or arrival position")


def run_case(case, speed, params):
    prefix = f"/tracking_test_{os.getpid()}_{case}"
    mappings = {
        params["OdomSubTopic"]: "odom", params["PathSubTopic"]: "path",
        params["DesPointSubTopic"]: "goal", params["LocalizationSubTopic"]: "pose",
        params["CmdPubTopic"]: "cmd", params["BrakePubTopic"]: "brake", "/tracking/state": "state",
        "/tf": "tf", "/tf_static": "tf_static", "/tracking/input_timing": "input_timing",
    }
    command = [str(EXECUTABLE), "--ros-args", "--params-file", str(PARAMS),
               "-p", f"Linear_max:={speed}", "-p", f"desired_speed:={speed}"]
    for source, target in mappings.items():
        command.extend(["-r", f"{source}:={prefix}/{target}"])
    node = rclpy.create_node("model", namespace=prefix)
    print(f"{case} ({speed:.1f} m/s)", flush=True)
    try:
        with tempfile.TemporaryFile(mode="w+") as log, subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT
        ) as process:
            try:
                trial = Trial(node, case, process, params)
                trial.start()
                if case == "faults":
                    trial.check_faults()
                else:
                    trial.check_tracking(speed)
            except RuntimeError:
                log.seek(0)
                print("".join(log.readlines()[-12:]), end="", flush=True)
                raise
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        process.kill()
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", action="append", choices=CASES, help="repeat to choose multiple cases")
    parser.add_argument("--speed", type=float, choices=(0.2, 0.5), default=0.2, help="linear speed cap in m/s")
    args = parser.parse_args()
    params = yaml.safe_load(PARAMS.read_text())["/path_follow"]["ros__parameters"]
    # Keep the simulator's ROS environment private when its metrics are imported elsewhere.
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(37 + os.getpid() % 50)
    rclpy.init(args=[])
    try:
        for case in args.case or CASES:
            run_case(case, args.speed, params)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
