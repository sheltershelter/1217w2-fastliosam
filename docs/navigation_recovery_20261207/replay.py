"""Run the production navigation nodes on recorded inputs in a localhost ROS domain."""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml
from feedback import Feedback

NSEC = 10**9
INPUTS = {
    "/tf", "/tf_static", "/ndt_out/ndt_pose", "/odom_by_imu_gnss",
    "/ins/heading_invalid", "/grid_cost_map/local_occupancy_grid_map",
    "/grid_cost_map/local_grid_map", "/chassis/measured_twist", "/move_base_simple/goal",
}
RAW_MAP = "/grid_cost_map/global_occupancy_grid_map"
PROCESSED = "/processed_map"
PATH = "/global_planning/path"
METRICS = "/tracking/metrics"
COMMAND = "/offline_review/cmd_vel"
BRAKE = "/offline_review/brake"


def header_ns(header):
    return header.stamp.sec * NSEC + header.stamp.nanosec


def read_bag(bag):
    events, snapshots, types = [], {}, {}
    for split in sorted(bag.glob("*.db3")):
        with sqlite3.connect(split.resolve().as_uri() + "?mode=ro", uri=True) as db:
            topics = {i: (name, kind) for i, name, kind in db.execute("SELECT id,name,type FROM topics")
                      if name in INPUTS or name in (RAW_MAP, PROCESSED, METRICS)}
            for topic_id, (name, kind) in topics.items():
                types[name] = get_message(kind)
                rows = db.execute("SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
                                  (topic_id,))
                if name in (RAW_MAP, PROCESSED, METRICS):
                    row = rows.fetchone()
                    if row is not None and name not in snapshots:
                        t, data = row
                        snapshots[name] = t, deserialize_message(data, types[name])
                else:
                    events.extend((t, name, data) for t, data in rows)
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    origin = meta["starting_time"]["nanoseconds_since_epoch"]
    return origin, sorted(events, key=lambda row: row[0]), snapshots, types


def stop_process(child):
    if child.poll() is not None:
        return
    child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=4)
    except subprocess.TimeoutExpired:
        child.kill()
        child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--domain", required=True, type=int)
    parser.add_argument("--until", type=float, help="stop at this time from the start of the bag")
    parser.add_argument("--live", choices=("on", "off", "auto"), default="auto")
    parser.add_argument("--feedback-from", type=float, help="close the loop from this tracking-relative time")
    parser.add_argument("--debug-global", action="store_true")
    args = parser.parse_args()
    if not 100 <= args.domain <= 231:
        parser.error("select an isolated ROS domain from 100 to 231")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1")
    args.out.mkdir(parents=True, exist_ok=True)
    origin, events, snapshots, types = read_bag(args.bag)
    config = yaml.safe_load(args.params.read_text())
    global_params = config["/global_planning"]["ros__parameters"]
    raw, archived = snapshots[RAW_MAP][1], snapshots[PROCESSED][1]
    if raw.info != archived.info:
        raise ValueError("Archived base map and raw map do not share grid geometry")
    old_zero = json.loads(snapshots[METRICS][1].data)["stamp_ns"]
    feedback = None if args.feedback_from is None else Feedback(
        events, types, old_zero + int(args.feedback_from * NSEC))
    info = yaml.safe_load((args.bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    archived_live = any(entry["topic_metadata"]["name"] == PROCESSED and entry["message_count"] > 1
                        for entry in info["topics_with_message_count"])
    live = archived_live if args.live == "auto" else args.live == "on"
    global_params.update(enable_global_obstacle_replan=live, info_flag=False,
                         obstacle_replan_goal_stop_distance_m=config["/path_follow"]["ros__parameters"]["d_stop"])
    params = args.out / "effective_params.yaml"
    params.write_text(yaml.safe_dump(config))
    rclpy.init()
    node = rclpy.create_node("navigation_bag_replay")
    reliable = QoSProfile(depth=20)
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    best = QoSProfile(depth=15, reliability=ReliabilityPolicy.BEST_EFFORT)
    publishers = {name: node.create_publisher(types[name], name, durable if name == "/tf_static" else reliable)
                  for name in INPUTS.intersection(types)}
    clock_type = get_message("rosgraph_msgs/msg/Clock")
    clock = node.create_publisher(clock_type, "/clock", reliable)
    base_pub = node.create_publisher(type(raw), RAW_MAP, durable)

    output = defaultdict(list)

    def elapsed(stamp=None):
        return ((clock_ns if stamp is None else stamp) - old_zero) / NSEC

    def metrics_cb(msg):
        record = json.loads(msg.data)
        record["t"] = elapsed(record["stamp_ns"])
        output["metrics"].append(record)

    def grid_cb(msg):
        if not output["baseline_match"]:
            output["baseline_match"].append(sum(a != b for a, b in zip(msg.data, archived.data)))
        output["maps"].append({"t": elapsed(header_ns(msg.header)),
                               "added_100": sum(a == 100 and b != 100 for a, b in zip(msg.data, archived.data)),
                               "removed_100": sum(a != 100 and b == 100 for a, b in zip(msg.data, archived.data))})

    def command_cb(msg):
        output["commands"].append(dict(t=elapsed(), v=msg.linear.x, w=msg.angular.z))
        if feedback is not None:
            feedback.request[:] = msg.linear.x, msg.angular.z

    def brake_cb(msg):
        output["brakes"].append(dict(t=elapsed(), active=msg.data))
        if feedback is not None:
            feedback.braking = msg.data

    node.create_subscription(get_message("std_msgs/msg/String"), METRICS, metrics_cb, best)
    node.create_subscription(get_message("nav_msgs/msg/Path"), PATH,
        lambda msg: output["paths"].append(dict(t=elapsed(), goal_stamp_ns=header_ns(msg.header),
                                                count=len(msg.poses))), reliable)
    node.create_subscription(type(archived), PROCESSED, grid_cb, reliable)
    node.create_subscription(get_message("rcl_interfaces/msg/Log"), "/rosout",
        lambda msg: output["logs"].append(dict(t=elapsed(), node=msg.name, level=msg.level, msg=msg.msg)), best)
    node.create_subscription(get_message("geometry_msgs/msg/Twist"), COMMAND, command_cb, reliable)
    node.create_subscription(get_message("std_msgs/msg/Bool"), BRAKE, brake_cb, reliable)

    programs = {"global_planning": "global_planning", "local_planning": "local_planning",
                "tracking": "main_path_follow"}
    clock_ns = origin
    try:
        with ExitStack() as stack:
            children = []
            for package, program in programs.items():
                log = stack.enter_context((args.out / (package + ".log")).open("w"))
                executable = args.install / package / "lib" / package / program
                debug = ["--log-level", "global_planning:=debug"] if args.debug_global and package == "global_planning" else []
                child = subprocess.Popen([str(executable.resolve()), "--ros-args", "--params-file", str(params),
                    "-p", "use_sim_time:=true", "-r", f"/cmd_vel:={COMMAND}", "-r", f"/brake:={BRAKE}", *debug],
                    stdout=log, stderr=subprocess.STDOUT)
                stack.callback(stop_process, child)
                children.append(child)
            discovery_limit = time.monotonic() + 8
            while base_pub.get_subscription_count() < 1 or publishers["/move_base_simple/goal"].get_subscription_count() < 2:
                if time.monotonic() > discovery_limit or any(child.poll() is not None for child in children):
                    raise RuntimeError("Navigation nodes failed to discover inputs")
                rclpy.spin_once(node, timeout_sec=0.02)
            wall_start = time.monotonic()

            def publish_clock(ns):
                msg = clock_type()
                msg.clock.sec, msg.clock.nanosec = divmod(ns, NSEC)
                clock.publish(msg)

            publish_clock(origin)
            base_pub.publish(raw)
            event_index = 0
            end = events[-1][0] + NSEC // 4
            if args.until is not None:
                end = min(end, origin + int(args.until * NSEC))
            while clock_ns < end:
                clock_ns = min(origin + int((time.monotonic() - wall_start) * NSEC), end)
                if feedback is not None:
                    feedback.tick(clock_ns)
                    if feedback.stop_reason:
                        break
                publish_clock(clock_ns)
                while event_index < len(events) and events[event_index][0] <= clock_ns:
                    _, name, data = events[event_index]
                    msg = deserialize_message(data, types[name])
                    if feedback is not None:
                        msg = feedback.transform_input(name, msg)
                    publishers[name].publish(msg)
                    if name == "/move_base_simple/goal":
                        output["goals"].append(dict(t=elapsed(), stamp=header_ns(msg.header)))
                    event_index += 1
                for _ in range(40):
                    rclpy.spin_once(node, timeout_sec=0.0)
                if any(child.poll() is not None for child in children):
                    raise RuntimeError("A navigation node exited during replay")
                time.sleep(0.008)
    finally:
        output["metadata"] = dict(bag=str(args.bag), origin=origin, tracking_zero=old_zero,
                                  input_events=len(events), live_replanning=live)
        if feedback is not None:
            output["feedback"] = dict(trace=feedback.trace, stop_reason=feedback.stop_reason,
                                      last_support_delta=feedback.last_support_delta)
        (args.out / "trace.json").write_text(json.dumps(output))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
