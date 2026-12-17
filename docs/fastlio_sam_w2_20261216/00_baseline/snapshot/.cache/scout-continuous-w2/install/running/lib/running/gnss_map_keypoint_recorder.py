#!/usr/bin/env python3
"""Sample GNSS fixes by distance and pair them with map-frame vehicle TF."""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                        qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class GnssMapKeypointRecorder(Node):
    def __init__(self):
        super().__init__("gnss_map_keypoint_recorder")
        self.declare_parameter("gnss_topic", "/gnss")
        self.declare_parameter("origin_topic", "/gnss_origin")
        self.declare_parameter("output_topic", "/map_saver/gnss_map_points")
        self.declare_parameter("target_frame", "map")
        self.declare_parameter("vehicle_frame", "veh")
        self.distance_step = self.declare_parameter("sample_step_m", 2.0).value
        self.max_points = self.declare_parameter("max_calibration_points", 50).value
        if not math.isfinite(self.distance_step) or self.distance_step <= 0.0 or self.max_points < 2:
            raise ValueError("Invalid GNSS/map calibration sampling parameters")
        self.target_frame = self.get_parameter("target_frame").value
        self.vehicle_frame = self.get_parameter("vehicle_frame").value
        self.origin = None
        self.points = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(
            String, self.get_parameter("output_topic").value, latched_qos)
        self.create_subscription(
            NavSatFix, self.get_parameter("origin_topic").value,
            self.on_origin, latched_qos)
        self.create_subscription(
            NavSatFix, self.get_parameter("gnss_topic").value,
            self.on_fix, qos_profile_sensor_data)
        self.publish_points()

    @staticmethod
    def valid(msg):
        return (msg.status.status >= 0 and
                all(math.isfinite(v) for v in
                    (msg.latitude, msg.longitude, msg.altitude)) and
                abs(msg.latitude) <= 90.0 and abs(msg.longitude) <= 180.0)

    def on_origin(self, msg):
        if self.origin is None and self.valid(msg):
            self.origin = {key: getattr(msg, key) for key in ("latitude", "longitude", "altitude")}
            self.publish_points()

    def on_fix(self, msg):
        if self.origin is None or not self.valid(msg) or msg.header.stamp.sec < 0 or (
                msg.header.stamp.nanosec >= 1_000_000_000):
            return
        try:
            # The newest complete TF chain carries an actual sample time.
            # Querying at the fix stamp could hide gaps in interpolated TF.
            transform = self.tf_buffer.lookup_transform(self.target_frame, self.vehicle_frame, Time())
        except TransformException:
            return
        fix_ns = Time.from_msg(msg.header.stamp).nanoseconds
        tf_ns = Time.from_msg(transform.header.stamp).nanoseconds
        position = transform.transform.translation
        if fix_ns <= 0 or tf_ns <= 0 or abs(fix_ns - tf_ns) > 100_000_000 or not all(
                math.isfinite(v) for v in (position.x, position.y, position.z)):
            return

        distance = 0.0
        if self.points:
            previous = self.points[-1]
            if fix_ns <= previous["gnss_stamp_ns"] or tf_ns <= previous["tf_stamp_ns"]:
                return
            slam_step = math.hypot(position.x - previous["map_x"], position.y - previous["map_y"])
            meters = math.pi / 180 * 6371000.0
            gnss_step = math.hypot(
                (msg.longitude - previous["longitude"]) * math.cos(math.radians(previous["latitude"])),
                msg.latitude - previous["latitude"]) * meters
            if slam_step < self.distance_step or not 0.7 * slam_step <= gnss_step <= 1.3 * slam_step:
                return
            distance = previous["distance_m"] + gnss_step

        self.points.append({
            "distance_m": distance,
            "longitude": msg.longitude,
            "latitude": msg.latitude,
            "altitude": msg.altitude,
            "map_x": position.x,
            "map_y": position.y,
            "map_z": position.z,
            "gnss_stamp_ns": fix_ns,
            "tf_stamp_ns": tf_ns,
        })
        if len(self.points) > self.max_points:
            # Preserve the first and most recent point while thinning the
            # most densely sampled part of the route.
            remove = min(range(1, len(self.points) - 1), key=lambda i:
                         self.points[i + 1]["distance_m"] - self.points[i - 1]["distance_m"])
            del self.points[remove]
        self.publish_points()
        self.get_logger().info(f"sampled GNSS/map point at {distance:.2f} m")

    def publish_points(self):
        msg = String()
        msg.data = json.dumps({"origin": self.origin, "points": self.points}, allow_nan=False)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = GnssMapKeypointRecorder()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
