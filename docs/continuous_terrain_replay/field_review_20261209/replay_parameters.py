#!/usr/bin/env python3
"""Replay stage4_w2_flat_20261209_1030 into local_planning with configurable rear_collision_circle_spacing
and collect output metrics (empty SpeedProfiledPath, mode=0, no valid terrain trajectory logs, target speeds).
"""
import argparse
import json
import os
import math
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from common.msg import NavigationFallback, SpeedProfiledPath
from nav_msgs.msg import Path
from rcl_interfaces.msg import Log

BAG_DIR = "/home/shelter/data/bags/stage4_w2_flat_20261209_1030"
PARAMS_FILE = "/home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml"
INPUT_TOPICS = [
    "/ndt_out/ndt_pose",
    "/grid_cost_map/local_grid_map",
    "/grid_cost_map/local_occupancy_grid_map",
    "/global_planning/path",
    "/odom_by_imu_gnss",
    "/chassis/measured_twist",
    "/tf",
    "/tf_static",
]


PHASES = {
    "startup": lambda t: t is None or t < 1.2,
    "driving": lambda t: t is not None and 1.2 <= t < 57.98 and not 24.90 <= t <= 25.50,
    "global_replan_gap": lambda t: t is not None and 24.90 <= t <= 25.50,
    "post_goal_reached": lambda t: t is not None and 57.98 <= t <= 82.80,
    "window_26_33": lambda t: t is not None and 26.0 <= t <= 33.5,
    "outside_window": lambda t: t is not None and t > 82.80,
}


def summarize(events, predicate):
    result = {}
    for name, phase in PHASES.items():
        group = [event for event in events if phase(event[0])]
        times = [event[0] for event in group if predicate(event)]
        result[name] = dict(total=len(group), count=len(times), times=times)
    return result


class Collector(Node):
    def __init__(self, bag_start_ns: int):
        super().__init__("replay_collector")
        self.bag_start_ns = bag_start_ns
        self.profiled = []
        self.fallback = []
        self.pdt = []
        self.warnings = []
        self.offsets = []
        self.reference = None
        self.create_subscription(Path, "/local_path_in_veh", self.on_reference, 200)
        self.create_subscription(Path, "/offset_path_in_veh", self.on_offset, 200)

        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(SpeedProfiledPath, "/local_planning/speed_profiled_path", self.on_profiled, qos)
        self.create_subscription(NavigationFallback, "/local_planning/navigation_fallback", self.on_fb, qos)
        self.create_subscription(Path, "/local_planning/pdt_path_in_map", self.on_pdt, qos)
        self.create_subscription(Log, "/rosout", self.on_log, qos)

    def on_reference(self, msg):
        self.reference = msg

    def on_offset(self, msg):
        if not msg.poses or self.reference is None or not self.reference.poses:
            return
        a = msg.poses[-1].pose.position
        b = self.reference.poses[-1].pose
        q = b.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        offset = -(a.x-b.position.x)*math.sin(yaw)+(a.y-b.position.y)*math.cos(yaw)
        self.offsets.append((self._rel_t(), offset))

    def _rel_t(self):
        now_ns = self.get_clock().now().nanoseconds
        return (now_ns - self.bag_start_ns) / 1e9 if now_ns else None

    def on_profiled(self, msg: SpeedProfiledPath):
        self.profiled.append((self._rel_t(), not msg.path.poses, float(msg.target_speed_mps)))

    def on_fb(self, msg: NavigationFallback):
        stamp = msg.issued_at.sec * 10**9 + msg.issued_at.nanosec
        self.fallback.append(((stamp - self.bag_start_ns) / 1e9 if stamp else None, int(msg.mode)))

    def on_pdt(self, msg: Path):
        self.pdt.append((self._rel_t(), not msg.poses))

    def on_log(self, msg: Log):
        if msg.name == "local_planning" and "no valid terrain trajectory" in msg.msg:
            self.warnings.append((self._rel_t(), msg.msg))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rear-spacing", type=float, required=True)
    parser.add_argument("--out-json", type=str, required=True)
    parser.add_argument("--override", action="append", default=[])
    args = parser.parse_args()

    bag_start_ns = 1796783440974028989

    rclpy.init()
    node = Collector(bag_start_ns)
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])

    spin_stop = threading.Event()
    def spin_fn():
        while rclpy.ok() and not spin_stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)

    spin_thread = threading.Thread(target=spin_fn, daemon=True)
    spin_thread.start()

    lp_cmd = [
        "/home/shelter/.cache/scout-continuous-w2/install/local_planning/lib/local_planning/local_planning",
        "--ros-args",
        "--params-file", PARAMS_FILE,
        "-p", "use_sim_time:=true",
        "-p", f"rear_collision_circle_spacing:={args.rear_spacing}",
    ]
    for override in args.override:
        lp_cmd.extend(["-p", override])
    lp_proc = subprocess.Popen(lp_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    lp_logs = []
    def read_lp():
        for line in lp_proc.stdout:
            lp_logs.append(line.rstrip())
    log_thread = threading.Thread(target=read_lp, daemon=True)
    log_thread.start()

    time.sleep(1.5)

    bag_cmd = [
        "ros2", "bag", "play", BAG_DIR,
        "--clock", "100",
        "--rate", "1.0",
        "--topics", *INPUT_TOPICS,
    ]
    bag_proc = subprocess.run(bag_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    planner_exited_early = lp_proc.poll() is not None
    if not planner_exited_early:
        lp_proc.send_signal(signal.SIGINT)
        try:
            lp_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            lp_proc.kill()
            lp_proc.wait(timeout=5)
    log_thread.join(timeout=2)

    spin_stop.set()
    spin_thread.join(timeout=2)
    node.destroy_node()
    rclpy.shutdown()

    metrics = {
        "profiled_empty": summarize(node.profiled, lambda e: e[1]),
        "pdt_empty": summarize(node.pdt, lambda e: e[1]),
        "fallback_mode0": summarize(node.fallback, lambda e: e[1] == 0),
        "terrain_warnings": summarize(node.warnings, lambda e: True),
        "target_030": summarize(node.profiled, lambda e: not e[1] and round(e[2], 2) == 0.30),
    }
    result = {
        "overrides": args.override,
        "rear_spacing": args.rear_spacing,
        "bag_returncode": bag_proc.returncode,
        "planner_exited_early": planner_exited_early,
        "planner_returncode": lp_proc.returncode,
        "warning_count_stdout": sum("no valid terrain trajectory" in l for l in lp_logs),
        "lp_logs": lp_logs,
        "bag_log": bag_proc.stdout,
        "metrics": metrics,
        "events": dict(profiled=node.profiled, pdt=node.pdt, fallback=node.fallback, warnings=node.warnings, offsets=node.offsets),
    }
    with open(args.out_json, "w") as f:
        json.dump(result, f, indent=2)
    print(json.dumps({key: result[key] for key in (
        "rear_spacing", "bag_returncode", "planner_exited_early", "planner_returncode", "warning_count_stdout")}, indent=2))
    for name, phases in metrics.items():
        print(name, {phase: (entry["count"], entry["total"]) for phase, entry in phases.items()})
    if planner_exited_early or bag_proc.returncode or not node.profiled:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
