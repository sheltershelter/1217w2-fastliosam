"""Replay a short window with modelled chassis feedback and reprojected recorded grids."""
from bisect import bisect_right
from collections import deque
import math

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# Parameters previously fitted for the SCOUT MINI full-map replay.
PLANT = ((1.007151597968059, 0.17204359354973467, 0.11),
         (0.9733191453747151, 0.15422577993828643, 0.09))
NSEC = 10**9


def stamp_ns(header):
    return header.stamp.sec * NSEC + header.stamp.nanosec


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotate(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


def set_pose(point, orientation, pose):
    point.x, point.y = float(pose[0]), float(pose[1])
    orientation.x = orientation.y = 0.0
    orientation.z, orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)


class Feedback:
    def __init__(self, events, types, start_ns):
        self.start_ns = start_ns
        self.recorded_poses = {}
        self.recorded_wheels = []
        for received, topic, blob in events:
            if topic == "/ndt_out/ndt_pose":
                msg = deserialize_message(blob, types[topic])
                p = msg.pose.position
                self.recorded_poses[stamp_ns(msg.header)] = np.array([p.x, p.y, yaw(msg.pose.orientation)])
            elif topic == "/chassis/measured_twist":
                twist = deserialize_message(blob, types[topic]).twist
                self.recorded_wheels.append((received, twist.linear.x, twist.angular.z))
        self.recorded_stamps = sorted(self.recorded_poses)
        self.wheel_stamps = [w[0] for w in self.recorded_wheels]
        self.history = []
        self.history_stamps = []
        self.speed = np.zeros(2)
        self.request = np.zeros(2)
        self.braking = True
        self.commands = deque([(0, np.zeros(2))])
        self.trace = []
        self.stop_reason = None
        self.last_support_delta = (0.0, 0.0)

    def recorded_pose(self, ns):
        exact = self.recorded_poses.get(ns)
        if exact is not None:
            return exact
        index = bisect_right(self.recorded_stamps, ns)
        if not 0 < index < len(self.recorded_stamps):
            return self.recorded_poses[self.recorded_stamps[0 if index == 0 else -1]]
        left, right = self.recorded_stamps[index - 1:index + 1]
        a, b = self.recorded_poses[left], self.recorded_poses[right]
        distance = np.r_[b[:2] - a[:2], math.remainder(b[2] - a[2], 2 * math.pi)]
        return a + distance * ((ns - left) / (right - left))

    def pose_at(self, ns):
        index = bisect_right(self.history_stamps, ns) - 1
        if index < 0:
            return self.recorded_pose(ns)
        return self.history[index]

    def tick(self, ns):
        if ns < self.start_ns:
            return
        request = np.zeros(2) if self.braking else self.request.copy()
        self.commands.append((ns, request))
        while len(self.commands) > 1 and self.commands[1][0] < ns - NSEC // 2:
            self.commands.popleft()
        if not self.history:
            pose = self.recorded_pose(ns).copy()
            last = max(0, bisect_right(self.wheel_stamps, ns) - 1)
            self.speed = np.array(self.recorded_wheels[last][1:])
        else:
            pose = self.history[-1].copy()
            dt = (ns - self.history_stamps[-1]) / NSEC
            rates = []
            for i, (gain, tau, delay) in enumerate(PLANT):
                value = next(c[i] for t, c in reversed(self.commands) if t <= ns - int(delay * NSEC))
                alpha = math.exp(-dt / tau)
                rates.append(alpha * self.speed[i] + (1 - alpha) * gain * value)
            v, w = (self.speed + rates) / 2
            if self.braking:
                v = min(v, max(0.0, self.speed[0] - 2.0 * dt))
                rates[0] = min(v, rates[0])
            middle = pose[2] + w * dt / 2
            pose += [v * dt * math.cos(middle), v * dt * math.sin(middle), w * dt]
            self.speed = np.array(rates)
        self.history_stamps.append(ns)
        self.history.append(pose)
        reference = self.recorded_pose(ns)
        shift = np.linalg.norm(pose[:2] - reference[:2])
        heading = abs(math.remainder(pose[2] - reference[2], 2 * math.pi))
        self.last_support_delta = float(shift), heading
        if shift > 1.5 or heading > math.pi / 4:
            self.stop_reason = "outside the recorded scan viewpoint support"
        self.trace.append(dict(stamp_ns=ns, pose=pose.tolist(), speed=self.speed.tolist(),
                               recorded_pose=reference.tolist(), braking=self.braking))

    def warp(self, values, ns, origin, resolution, invalid, preserve_hard=False):
        if ns < self.start_ns:
            return values
        source = self.recorded_pose(ns)
        target = self.pose_at(ns)
        rows, cols = values.shape
        y, x = np.indices(values.shape)
        centers = origin + (np.stack((x, y), axis=-1) + 0.5) * resolution
        source_xy = (centers @ rotate(target[2]) + target[:2] - source[:2]) @ rotate(-source[2])
        col, row = np.floor((source_xy - origin) / resolution).astype(int).transpose(2, 0, 1)
        valid = (col >= 0) & (row >= 0) & (col < cols) & (row < rows)
        result = np.full(values.shape, invalid, dtype=values.dtype)
        result[valid] = values[row[valid], col[valid]]
        if preserve_hard:
            hard_y, hard_x = np.where(values > 50)
            points = origin + (np.column_stack((hard_x, hard_y)) + 0.5) * resolution
            points = (points @ rotate(source[2]) + source[:2] - target[:2]) @ rotate(-target[2])
            hard_x2, hard_y2 = np.floor((points - origin) / resolution).astype(int).T
            inside = (hard_x2 >= 0) & (hard_y2 >= 0) & (hard_x2 < cols) & (hard_y2 < rows)
            np.maximum.at(result, (hard_y2[inside], hard_x2[inside]), values[hard_y[inside], hard_x[inside]])
        return result

    def transform_input(self, topic, msg):
        if topic == "/tf":
            for transform in msg.transforms:
                if transform.child_frame_id == "veh":
                    ns = stamp_ns(transform.header)
                    transform.header.frame_id = "map"
                    set_pose(transform.transform.translation, transform.transform.rotation, self.pose_at(ns))
            return msg
        if not hasattr(msg, "header") or stamp_ns(msg.header) < self.start_ns:
            return msg
        ns = stamp_ns(msg.header)
        if topic == "/chassis/measured_twist":
            msg.twist.linear.x, msg.twist.angular.z = map(float, self.speed)
        elif topic == "/ndt_out/ndt_pose":
            set_pose(msg.pose.position, msg.pose.orientation, self.pose_at(ns))
        elif topic == "/odom_by_imu_gnss":
            msg.twist.twist.linear.x, msg.twist.twist.angular.z = map(float, self.speed)
        elif topic == "/grid_cost_map/local_occupancy_grid_map":
            info = msg.info
            origin = np.array([info.origin.position.x, info.origin.position.y])
            values = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
            msg.data = self.warp(values, ns, origin, info.resolution, -1, preserve_hard=True).ravel().tolist()
        elif topic == "/grid_cost_map/local_grid_map":
            if msg.outer_start_index or msg.inner_start_index:
                raise ValueError("Feedback replay requires an unshifted recorded grid-map buffer")
            info = msg.info
            shape = round(info.length_y / info.resolution), round(info.length_x / info.resolution)
            origin = np.array([info.pose.position.x - info.length_x / 2,
                               info.pose.position.y - info.length_y / 2])
            index = msg.layers.index("elevation_low")
            values = np.asarray(msg.data[index].data, dtype=np.float32)[::-1].reshape(shape)
            msg.data[index].data = self.warp(values, ns, origin, info.resolution, np.nan).ravel()[::-1].tolist()
        return msg
