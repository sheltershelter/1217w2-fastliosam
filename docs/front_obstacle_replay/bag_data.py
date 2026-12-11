"""Read-only access to the split SQLite bag and exact sensor-header association."""
from bisect import bisect_left, bisect_right
from collections import defaultdict
from datetime import datetime
from pathlib import Path
import json
import math
import sqlite3
import struct
from zoneinfo import ZoneInfo

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ZONE = ZoneInfo("Asia/Shanghai")
NSEC = 1_000_000_000
ROOT = Path(__file__).resolve().parents[2]
BAG = ROOT / "bags/navigation_20261126_135544_342810"
RAW = "/rslidar_points_fairy"
SCAN = "/all_lidars_preprocessed_ros"
GRID = "/grid_cost_map/local_occupancy_grid_map"
NDT = "/ndt_out/ndt_pose"
WHEEL = "/chassis/measured_twist"
TRACK = "/tracking/metrics"
CHASSIS = "/chassis/state"
ROUTE = "/global_planning/path"
GOAL = "/move_base_simple/goal"
WINDOWS = {
    "turn2": ("13:57:17.400", "13:57:32.600"),
    "turn4": ("13:58:46.800", "13:59:03.000"),
    "bollard": ("13:59:19.000", "13:59:35.000"),
}


def time_ns(clock):
    return round(datetime.fromisoformat("2026-11-26T" + clock).replace(tzinfo=ZONE).timestamp() * NSEC)


def clock(ns):
    seconds, nanoseconds = divmod(int(ns), NSEC)
    return datetime.fromtimestamp(seconds, ZONE).strftime("%H:%M:%S") + f".{nanoseconds // 1000000:03d}"


def header_ns(header):
    return header.stamp.sec * NSEC + header.stamp.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cloud_xyz(msg):
    if msg.is_bigendian or msg.row_step != msg.point_step * msg.width:
        raise ValueError("Unexpected endian or row padding in bag cloud")
    names = ["x", "y", "z"]
    fields = {f.name: f for f in msg.fields}
    dtype = np.dtype(dict(names=names, formats=["<f4"] * 3,
                          offsets=[fields[k].offset for k in names], itemsize=msg.point_step))
    a = np.frombuffer(msg.data, dtype=dtype)
    return np.column_stack([a[k] for k in names])


def rotate(yaw_angle):
    c, s = math.cos(yaw_angle), math.sin(yaw_angle)
    return np.array([[c, s], [-s, c]])


def reproject(points, original, moving):
    result = points.copy()
    result[:, :2] = (points[:, :2] @ rotate(original[2]) + np.asarray(original[:2]) -
                      np.asarray(moving[:2])) @ rotate(-moving[2])
    return result


class Series:
    def __init__(self, rows):
        self.rows = sorted(rows, key=lambda item: item[0])
        self.times = [r[0] for r in self.rows]

    def at(self, stamp):
        i = bisect_right(self.times, stamp) - 1
        return self.rows[i] if i >= 0 else None


class Bag:
    def __init__(self, path):
        self.connections, self.types = [], {}
        self.messages = defaultdict(list)
        self.scans = {}
        for file in sorted(path.glob("*.db3")):
            conn = sqlite3.connect(file.resolve().as_uri() + "?mode=ro", uri=True)
            self.connections.append(conn)
            for topic_id, name, typename in conn.execute("SELECT id,name,type FROM topics"):
                if name not in (RAW, SCAN, GRID, NDT, WHEEL, TRACK, CHASSIS, ROUTE, GOAL, "/tf_static"):
                    continue
                self.types[name] = get_message(typename)
                if name in (RAW, SCAN, GRID):
                    sql = "SELECT timestamp,id,substr(data,1,12) FROM messages WHERE topic_id=?"
                    for recv, row, prefix in conn.execute(sql, (topic_id,)):
                        if prefix[:2] != b"\x00\x01":
                            raise ValueError("Unexpected CDR encapsulation")
                        sec, ns = struct.unpack_from("<iI", prefix, 4)
                        self.messages[name].append((sec * NSEC + ns, recv, conn, row))
                else:
                    sql = "SELECT timestamp,data FROM messages WHERE topic_id=?"
                    for recv, data in conn.execute(sql, (topic_id,)):
                        msg = deserialize_message(data, self.types[name])
                        self.messages[name].append((recv, msg))
        if not self.connections:
            raise FileNotFoundError(path)
        for topic in (RAW, SCAN, GRID):
            rows = sorted(self.messages[topic], key=lambda r: (r[0], r[1]))
            self.scans[topic] = [r[0] for r in rows], rows
        self.pose = {}
        for recv, msg in self.messages[NDT]:
            p = msg.pose
            self.pose[header_ns(msg.header)] = (p.position.x, p.position.y, yaw(p.orientation), recv)
        self.pose_stamps = sorted(self.pose)
        self.wheels = Series((recv, (m.twist.linear.x, m.twist.angular.z)) for recv, m in self.messages[WHEEL])
        self.track = Series((recv, json.loads(m.data)) for recv, m in self.messages[TRACK])
        self.chassis = Series((recv, json.loads(m.data)["control_mode"]) for recv, m in self.messages[CHASSIS])
        self.goals = sorted(self.messages[GOAL], key=lambda item: item[0])
        self.routes = Series((recv, m) for recv, m in self.messages[ROUTE] if m.poses)
        self.raw_shift = self.lidar_extrinsics()

    def lidar_extrinsics(self):
        translations = set()
        for _, msg in self.messages["/tf_static"]:
            for tf in msg.transforms:
                if tf.header.frame_id == "veh" and tf.child_frame_id == "rslidar_link":
                    q = tf.transform.rotation
                    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)
                    t = tf.transform.translation
                    translations.add((t.x, t.y, t.z))
        assert len(translations) == 1
        return np.array(translations.pop(), dtype=np.float32)

    def close(self):
        for conn in self.connections:
            conn.close()

    def load(self, topic, locator):
        _, _, conn, row = locator
        data, = conn.execute("SELECT data FROM messages WHERE id=?", (row,)).fetchone()
        return deserialize_message(data, self.types[topic])

    def match(self, topic, stamp):
        stamps, rows = self.scans[topic]
        lo, hi = bisect_left(stamps, stamp - 2000), bisect_right(stamps, stamp + 2000)
        return min(rows[lo:hi], key=lambda r: abs(r[0] - stamp), default=None)

    def ndt_at_scan(self, stamp):
        i = bisect_left(self.pose_stamps, stamp - 2000)
        if i < len(self.pose_stamps) and abs(self.pose_stamps[i] - stamp) <= 2000:
            return self.pose[self.pose_stamps[i]]
        return None

    def load_raw(self, locator):
        msg = self.load(RAW, locator)
        assert msg.header.frame_id == "rslidar_link"
        raw = cloud_xyz(msg) + self.raw_shift
        # Broad crop before reprojection. All low returns used by the detector fit here
        # as long as the simulated pose stays within the specified support region.
        crop = (np.abs(raw[:, :2]) <= 12).all(axis=1) & (raw[:, 2] >= -0.282501) & (raw[:, 2] <= 0.027501)
        return raw[crop]

    def load_scan(self, locator):
        msg = self.load(SCAN, locator)
        assert msg.header.frame_id == "veh"
        scan = cloud_xyz(msg)
        return scan[np.isfinite(scan).all(axis=1)]
