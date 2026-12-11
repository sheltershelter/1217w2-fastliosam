"""Run the Phase 0 fixtures and selected sensor frames through the ROS nodes."""
import argparse
from bisect import bisect_left
from contextlib import contextmanager
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "front_obstacle_replay"))
from bag_data import clock, cloud_xyz, header_ns
from closed_replay import cloud, stamp_msg


SCAN = "/all_lidars_preprocessed_ros"
RAW = "/rslidar_points_fairy"
GLOBAL_CLOUD = "/global_laser_cloud_map"
GLOBAL_GRID = "/grid_cost_map/global_occupancy_grid_map"
LOCAL_GRID = "/grid_cost_map/local_occupancy_grid_map"
GOAL = "/move_base_simple/goal"
ROUTE = "/global_planning/path"
NDT = "/ndt_out/ndt_pose"
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def costs(msg):
    return np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)


def cell(msg, x, y):
    info = msg.info
    return (math.floor((y - info.origin.position.y) / info.resolution),
            math.floor((x - info.origin.position.x) / info.resolution))


def histogram(msg):
    values = costs(msg)
    return {name: int(np.count_nonzero(mask)) for name, mask in {
        "unknown": values == -1, "zero": values == 0, "soft": (values >= 1) & (values <= 98),
        "soft_80_95": (values >= 80) & (values <= 95), "hard": values >= 99,
    }.items()}

def point_clearance(grid, x, y):
    values = costs(grid)
    row, col = cell(grid, x, y)
    if not (0 <= row < values.shape[0] and 0 <= col < values.shape[1]):
        return {"x": x, "y": y, "cost": None}
    clearance = {"x": x, "y": y, "cost": int(values[row, col])}
    for name, mask in (("unknown", values < 0), ("hard", values >= 99)):
        dy, dx = np.where(mask)
        clearance[f"nearest_{name}_m"] = (
            float(np.hypot(dx - col, dy - row).min() * grid.info.resolution) if len(dx) else None)
    return clearance


class RecordedBag:
    def __init__(self, directory):
        self.connections = [sqlite3.connect(f"{p.resolve().as_uri()}?mode=ro", uri=True)
                            for p in sorted(directory.glob("*.db3"))]
        if not self.connections:
            raise ValueError(f"No SQLite bag files in {directory}")

    def rows(self, topic):
        rows = []
        for connection in self.connections:
            found = connection.execute("SELECT id,type FROM topics WHERE name=?", (topic,)).fetchone()
            if found:
                index, typename = found
                message_type = get_message(typename)
                rows.extend((stamp, connection, row, message_type) for stamp, row in connection.execute(
                    "SELECT timestamp,id FROM messages WHERE topic_id=?", (index,)))
        return sorted(rows, key=lambda row: row[0])

    def by_header_stamp(self, topic):
        result = {}
        for connection in self.connections:
            found = connection.execute("SELECT id,type FROM topics WHERE name=?", (topic,)).fetchone()
            if found:
                index, typename = found
                message_type = get_message(typename)
                for stamp, row, prefix in connection.execute(
                        "SELECT timestamp,id,substr(data,1,12) FROM messages WHERE topic_id=?", (index,)):
                    if prefix[:2] != b"\x00\x01":
                        raise ValueError(f"Unexpected CDR format in {topic}")
                    sec, nanosec = struct.unpack_from("<iI", prefix, 4)
                    result[sec * 1_000_000_000 + nanosec] = (stamp, connection, row, message_type)
        return result

    @staticmethod
    def read(row):
        _, connection, row_id, typ = row
        (payload,) = connection.execute("SELECT data FROM messages WHERE id=?", (row_id,)).fetchone()
        return deserialize_message(payload, typ)

    def close(self):
        for connection in self.connections:
            connection.close()


class Replay:
    def __init__(self, prefix, params, output, mode, clearance_auto):
        self.prefix, self.params, self.output, self.mode = prefix, params, output, mode
        self.clearance_auto = clearance_auto
        self.node = rclpy.create_node("terrain_phase0_driver")
        self.global_cloud = self.node.create_publisher(PointCloud2, GLOBAL_CLOUD, LATCH)
        self.scan = self.node.create_publisher(PointCloud2, SCAN, 1)
        self.raw = self.node.create_publisher(PointCloud2, RAW, 1)
        self.tf = self.node.create_publisher(TFMessage, "/tf", 100)
        self.tf_static = self.node.create_publisher(TFMessage, "/tf_static", LATCH)
        self.goal = self.node.create_publisher(PoseStamped, GOAL, 1)
        self.global_grid = self.local_grid = self.processed = self.path = None
        for topic, attr, qos in ((GLOBAL_GRID, "global_grid", LATCH), (LOCAL_GRID, "local_grid", 1),
                                 ("/processed_map", "processed", LATCH)):
            self.node.create_subscription(OccupancyGrid, topic, lambda msg, a=attr: setattr(self, a, msg), qos)
        self.node.create_subscription(PathMsg, ROUTE, lambda msg: setattr(self, "path", msg), LATCH)
        self.children = []

    @contextmanager
    def launch(self):
        try:
            for pkg, exe in (("grid_cost_map", "build_cost_map"), ("global_planning", "global_planning")):
                package = self.prefix / pkg
                args = [str(package / "lib" / pkg / exe), "--ros-args"]
                if pkg == "grid_cost_map":
                    filters = package / "share" / pkg / "config" / "legacy_terrain_filters.yaml"
                    args += ["--params-file", str(filters)]
                args += ["--params-file", str(self.params)]
                if self.clearance_auto:
                    setting = ("global_clearance_auto:=true" if pkg == "grid_cost_map"
                               else "input_terrain_map_topic:=/grid_cost_map/global_terrain_cost")
                    args += ["-p", setting]
                with (self.output / f"{self.mode}_{pkg}.log").open("w") as log:
                    self.children.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT))
            self.wait(lambda: self.global_cloud.get_subscription_count() and self.scan.get_subscription_count()
                      and self.goal.get_subscription_count() and self.raw.get_subscription_count())
            yield self
        finally:
            for proc in self.children:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait(timeout=10)
            self.node.destroy_node()

    def wait(self, ready, seconds=30):
        end = time.monotonic() + seconds
        while not ready():
            if any(proc.poll() is not None for proc in self.children):
                raise RuntimeError(f"ROS node exited. See {self.mode}_*.log")
            if time.monotonic() > end:
                raise TimeoutError(f"Timed out waiting for ROS output ({self.mode})")
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def settle(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def set_map(self, message):
        old_global, old_processed = self.global_grid, self.processed
        self.global_cloud.publish(message)
        self.wait(lambda: self.global_grid is not old_global and self.processed is not old_processed)
        if not self.global_grid.info.width or not self.processed.info.width:
            raise RuntimeError("The terrain or processed grid is empty")

    def set_scan(self, scan, raw=None):
        # The terrain node consumes XYZ; repack the recorded coordinates without
        # the padding and ancillary fields from the LiDAR's message layout.
        scan = cloud(cloud_xyz(scan), scan.header.frame_id, header_ns(scan.header))
        if raw is not None:
            self.raw.publish(cloud(cloud_xyz(raw), raw.header.frame_id, header_ns(raw.header)))
            self.settle(0.020)
        start = time.monotonic()
        for _ in range(3):
            self.scan.publish(scan)
            try:
                self.wait(lambda: self.local_grid is not None and self.local_grid.header.stamp == scan.header.stamp,
                          seconds=4)
                return 1000.0 * (time.monotonic() - start)
            except TimeoutError:
                continue
        last_stamp = self.local_grid.header.stamp if self.local_grid is not None else None
        raise TimeoutError(f"{self.mode}: scan {scan.header} received no matching grid, last stamp {last_stamp}")

    def pose(self, ns, pose):
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "veh"
        transform.header.stamp = stamp_msg(ns)
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        return transform

    def plan(self, start, goal):
        message = deepcopy(goal)
        message.header.stamp = self.node.get_clock().now().to_msg()
        self.tf.publish(TFMessage(transforms=[self.pose(header_ns(message.header), start)]))
        self.settle(0.05)
        self.goal.publish(message)
        self.wait(lambda: self.path is not None and self.path.header.stamp == message.header.stamp)
        # A goal first publishes a cleared path, followed by the computed path.
        deadline = time.monotonic() + 3.0
        while not self.path.poses and time.monotonic() < deadline:
            self.settle(0.01)
        points = [(p.pose.position.x, p.pose.position.y) for p in self.path.poses]
        grid = costs(self.processed)
        return {"points": len(points), "length_m": sum(math.dist(a, b) for a, b in zip(points, points[1:])),
                "start": point_clearance(self.processed, start.position.x, start.position.y),
                "goal": point_clearance(self.processed, goal.pose.position.x, goal.pose.position.y),
                "poses_on_hard_or_unknown": sum(
                    int(value < 0 or value >= 99) for value in (grid[cell(self.processed, *p)] for p in points))}


def block_cloud(height, hole=False):
    axis = np.arange(-4.05, 4.1, 0.1)
    x, y = np.meshgrid(axis, axis)
    xy = np.column_stack((x.ravel(), y.ravel()))
    if hole:
        xy = xy[np.max(np.abs(xy - [2, 2]), axis=1) >= 0.85]
    return np.concatenate((np.column_stack((xy, np.zeros(len(xy)))),
                           np.column_stack((xy, np.full(len(xy), height)))))


def synthetic(replay):
    results = []
    for height in (0.05, 0.20, 0.40, 0.76, 0.80, 0.86, 1.50):
        ns = replay.node.get_clock().now().nanoseconds
        points = block_cloud(height, hole=True)
        replay.set_map(cloud(points, "map", ns))
        replay.set_scan(cloud(points, "veh", ns))
        row = {"height_m": height}
        for name in ("global_grid", "processed", "local_grid"):
            msg = getattr(replay, name)
            row[name] = int(costs(msg)[cell(msg, 0, 0)])
            row[f"{name}_hole"] = int(costs(msg)[cell(msg, 2, 2)])
        results.append(row)

    # Full-width soft band and two hard values exercise TSHAstar's normal ROS input.
    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.width, msg.info.height, msg.info.resolution = 100, 80, 0.25
    msg.info.origin.orientation.w = 1.0
    grid = np.zeros((80, 100), dtype=np.int8)
    grid[:, 36:49] = np.linspace(80, 95, 13, dtype=np.int8)
    grid[5:10, 20:30] = 99
    grid[65:70, 45:50] = 100
    grid[10:16, 60:65] = -1
    msg.data = grid.ravel().tolist()
    pub = replay.node.create_publisher(OccupancyGrid, GLOBAL_GRID, LATCH)
    replay.wait(lambda: pub.get_subscription_count() >= 2)
    old = replay.processed
    pub.publish(msg)
    replay.wait(lambda: replay.processed is not old)
    preserved = bool(np.array_equal(costs(replay.processed), grid))
    start, goal = PoseStamped(), PoseStamped()
    for pose, x in ((start, 3.0), (goal, 21.0)):
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = x, 9.0
        pose.pose.orientation.w = 1.0
    route = replay.plan(start.pose, goal)
    replay.node.destroy_publisher(pub)
    for name in ("global_grid", "processed", "local_grid"):
        vals = [row[name] for row in results]
        assert vals == sorted(vals) and vals[0] == 0 and vals[-1] == 100, (name, vals)
        assert all(80 <= results[i][name] <= 95 for i in (3, 4, 5)), (name, vals)
        assert all(row[f"{name}_hole"] == -1 for row in results), (name, results)
    assert preserved and route["points"] > 0 and route["poses_on_hard_or_unknown"] == 0, route

    # A local hole may borrow a prior only when the timestamped pose and
    # directly observed global footprint both exist.
    ns = replay.node.get_clock().now().nanoseconds
    replay.set_map(cloud(block_cloud(0.20, hole=False), "map", ns))
    prior_pose = PoseStamped().pose
    prior_pose.orientation.w = 1.0
    replay.tf.publish(TFMessage(transforms=[replay.pose(ns, prior_pose)]))
    replay.settle(0.05)
    replay.set_scan(cloud(block_cloud(0.20, hole=True), "veh", ns))
    values = costs(replay.local_grid)
    prior_value = int(values[cell(replay.local_grid, 2, 2)])
    beyond_prior = int(values[cell(replay.local_grid, 8, 8)])
    assert prior_value == 17 and beyond_prior == -1, (prior_value, beyond_prior)
    return {"height_fixtures": results, "global_cost_contract_preserved": preserved,
            "soft_band_route": route, "local_prior_fixture": {"supported": prior_value, "unsupported": beyond_prior}}


def replay_bag(replay, bag, frame_count, sensor_data):
    replay.tf_static.publish(TFMessage(transforms=sensor_data["static"]))
    replay.settle(0.05)
    replay.set_map(sensor_data["global_cloud"])
    report = {"global": histogram(replay.global_grid), "processed": histogram(replay.processed),
              "global_matches_recorded": bool(np.array_equal(costs(replay.global_grid), costs(sensor_data["global_grid"]))),
              "processed_matches_recorded": bool(np.array_equal(costs(replay.processed), costs(sensor_data["processed"])))}
    np.savez_compressed(replay.output / f"{replay.mode}_grids.npz",
                        global_grid=costs(replay.global_grid), processed=costs(replay.processed),
                        origin=(replay.processed.info.origin.position.x, replay.processed.info.origin.position.y),
                        resolution=replay.processed.info.resolution)
    scans = bag.rows(SCAN)
    raw_rows = bag.by_header_stamp(RAW)
    raw_stamps = sorted(raw_rows)
    pose_stamps = np.asarray([header_ns(pose.header) for pose in sensor_data["poses"]], dtype=np.int64)
    local_bag_rows = bag.by_header_stamp(LOCAL_GRID)
    frames = []
    local_costs = []
    for i in np.linspace(0, len(scans) - 1, frame_count, dtype=int):
        row = scans[i]
        scan = bag.read(row)
        stamp = header_ns(scan.header)
        nearest = int(np.argmin(np.abs(pose_stamps - stamp)))
        pose_gap = int(abs(pose_stamps[nearest] - stamp))
        if pose_gap <= 120_000_000:
            pose = sensor_data["poses"][nearest].pose
            replay.tf.publish(TFMessage(transforms=[replay.pose(stamp, pose)]))
            replay.settle(0.02)
        r = min(bisect_left(raw_stamps, stamp), len(raw_stamps) - 1)
        raw_stamp = min(raw_stamps[max(0, r - 1):r + 1], key=lambda value: abs(value - stamp))
        raw = bag.read(raw_rows[raw_stamp]) if abs(raw_stamp - stamp) <= 2000 else None
        ms = replay.set_scan(scan, raw)
        local_costs.append(costs(replay.local_grid))
        recorded = bag.read(local_bag_rows[stamp]) if stamp in local_bag_rows else None
        frames.append({"time": clock(row[0]), "stamp_ns": stamp, "nearest_ndt_gap_ms": pose_gap / 1e6,
                       "roundtrip_ms": ms, "replayed": histogram(replay.local_grid),
                       "recorded": histogram(recorded) if recorded is not None else None,
                       "identical_to_recorded": recorded is not None and
                       bool(np.array_equal(costs(recorded), costs(replay.local_grid)))})
    report["local_frames"] = frames
    info = replay.local_grid.info
    np.savez_compressed(replay.output / f"{replay.mode}_local_grids.npz",
                        grids=np.stack(local_costs), stamps_ns=[row["stamp_ns"] for row in frames],
                        origin=(info.origin.position.x, info.origin.position.y), resolution=info.resolution)
    report["goals"] = []
    for goal in sensor_data["goals"]:
        original = sensor_data["routes"].get(header_ns(goal.header))
        if original is not None:
            start = deepcopy(original.poses[0].pose)
            angle = math.atan2(original.poses[1].pose.position.y - start.position.y,
                               original.poses[1].pose.position.x - start.position.x)
            start.orientation.z, start.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
        else:
            start = sensor_data["poses"][int(np.argmin(np.abs(pose_stamps - header_ns(goal.header))))].pose
        report["goals"].append({"stamp_ns": header_ns(goal.header), **replay.plan(start, goal)})
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--params", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--overlay", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--frames", type=int, default=48)
    parser.add_argument("--global-gap-radius", type=float, default=0.0)
    parser.add_argument("--global-gap-cost", type=int, default=60)
    parser.add_argument("--clearance-auto", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(args.params.read_text())
    config["/grid_cost_map"]["ros__parameters"].update(
        enable_continuous_terrain=True, terrain_height_dead_m=0.06, terrain_height_lethal_m=0.90,
        terrain_global_gap_radius_m=args.global_gap_radius, terrain_global_gap_cost=args.global_gap_cost)
    config["/global_planning"]["ros__parameters"]["enable_continuous_terrain"] = True
    phase = args.out / "m1_params.yaml"
    phase.write_text("# Offline fixture only. Height thresholds are test inputs.\n" + yaml.safe_dump(config, sort_keys=False))

    bag = RecordedBag(args.bag)
    rclpy.init(args=[])
    try:
        with Replay(args.overlay, phase, args.out, "synthetic", False).launch() as replay:
            result = {"synthetic": synthetic(replay)}
        (args.out / "synthetic.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, ensure_ascii=False), flush=True)
        sensor_data = {
            "static": [t for row in bag.rows("/tf_static") for t in bag.read(row).transforms
                       if t.child_frame_id != "veh"],
            "global_cloud": bag.read(bag.rows(GLOBAL_CLOUD)[0]),
            "global_grid": bag.read(bag.rows(GLOBAL_GRID)[0]),
            "processed": bag.read(bag.rows("/processed_map")[0]),
            "poses": [bag.read(row) for row in bag.rows(NDT)],
            "goals": [bag.read(row) for row in bag.rows(GOAL)],
            "routes": {header_ns(path.header): path for path in
                       (bag.read(row) for row in bag.rows(ROUTE)) if len(path.poses) > 1},
        }
        for mode, prefix, params in (("baseline", args.baseline, args.params),
                                     ("continuous", args.overlay, phase)):
            with Replay(prefix, params, args.out, mode, args.clearance_auto).launch() as replay:
                result[mode] = replay_bag(replay, bag, args.frames, sensor_data)
            (args.out / "phase0_results.json").write_text(json.dumps(result, indent=2) + "\n")
            print(mode, result[mode]["global"], result[mode]["goals"], flush=True)
    finally:
        rclpy.try_shutdown()
        bag.close()


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    main()
