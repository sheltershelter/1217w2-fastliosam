#!/usr/bin/env python3
"""Convert DETA100 status and system-state records to legacy INS topics.

Input is the JSON std_msgs/String stream published on /ins/raw by deta100_ins.
The DETA100 system/filter status words are checked before any legacy output is
published. GNSS-derived positions also have to agree with recent INS motion.
"""
import json
import math
import statistics
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from builtin_interfaces.msg import Time
from std_msgs.msg import String
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped

from .recovery import GnssGapRecovery


EARTH_RADIUS_M = 6371000.0
SYSTEM_STATUS_NAMES = (
    "系统故障", "加表故障", "陀螺仪故障", "磁力计故障", "气压计故障",
    "GNSS故障", "加表超量程", "陀螺仪超量程", "磁力计超量程",
    "气压计超量程", "低温报警", "高温报警", "低电压报警",
    "高电压报警", "GNSS天线未连接", "数据输出溢出报警",
)
HEADING_INIT_MASK = 0x0004  # 单天线固件用此位表示航向标准差不超过 0.01 rad
MAX_HEADING_STD_AGE_SEC = 0.20
HEADING_STD_PAIR_WAIT_SEC = 0.05
WAITING_FOR_HEADING_STD = "等待与清零事件对应的 MSG_EULER_ORIEN_STD_DEV"
MAX_MOTION_GAP_SEC = 1.0
SPARSE_MOTION_INTERVAL_SEC = 0.25
MAX_UNOBSERVED_MOTION_SEC = 1.0
GAP_HORIZONTAL_ERROR_RATE_MPS = 1.0
GAP_VERTICAL_ERROR_RATE_MPS = 0.3
ANGLE_KEYS = ("roll", "pitch", "yaw")


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def angular_mean(values):
    """Circular mean in radians; an antipodal window has no defined mean."""
    sine = statistics.fmean(math.sin(v) for v in values)
    cosine = statistics.fmean(math.cos(v) for v in values)
    if math.hypot(sine, cosine) < 1e-6:
        raise ValueError("ambiguous IMU angle window (circular mean undefined)")
    return math.atan2(sine, cosine)


def quaternion_from_rpy(roll, pitch, yaw):
    """Create ROS-order (x, y, z, w) quaternion without extra ROS packages."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def geodetic_to_local_enu(latitude, longitude, latitude0, longitude0):
    """Same spherical local east/north projection used by the legacy node.

    DETA100 MSG_SYS_STATE latitude/longitude are radians; the legacy projection
    is unchanged except that it receives radians directly.
    """
    dlon = longitude - longitude0
    sin_lat, cos_lat = math.sin(latitude), math.cos(latitude)
    sin_ref, cos_ref = math.sin(latitude0), math.cos(latitude0)
    arg = sin_ref * sin_lat + cos_ref * cos_lat * math.cos(dlon)
    arg = max(-1.0, min(1.0, arg))
    central_angle = math.acos(arg)
    scale = central_angle / math.sin(central_angle) if abs(central_angle) > 1e-3 else 1.0
    east = scale * cos_lat * math.sin(dlon) * EARTH_RADIUS_M
    north = scale * (cos_ref * sin_lat - sin_ref * cos_lat * math.cos(dlon)) * EARTH_RADIUS_M
    return east, north


class GnssPositionGate:
    """Check measured positions against INS velocity integrated since the last trusted fix."""

    def __init__(self, horizontal_tolerance, vertical_tolerance, confirmation_samples):
        self.horizontal_tolerance = horizontal_tolerance
        self.vertical_tolerance = vertical_tolerance
        self.confirmation_samples = confirmation_samples
        self.has_trusted_fix = False
        self.confirmations = 0
        self.previous_motion = None
        self.reset_reference(None)

    def reject(self):
        self.confirmations = 0
        if not self.has_trusted_fix:
            self.reference = None

    def interrupt(self):
        self.reject()
        if self.previous_motion is not None:
            self.previous_motion = (self.previous_motion[0], None)

    def observe_motion(self, stamp, velocity):
        if self.previous_motion is not None and self.reference is not None:
            previous_stamp, previous_velocity = self.previous_motion
            dt = stamp - previous_stamp
            if previous_velocity is None or dt > SPARSE_MOTION_INTERVAL_SEC:
                # Missing motion samples increase uncertainty until the next trusted fix.
                self.reject()
                self.unobserved_motion_sec = min(
                    self.unobserved_motion_sec + dt, MAX_UNOBSERVED_MOTION_SEC)
            if previous_velocity is not None:
                step = tuple((old + new) * (0.5 * dt)
                             for old, new in zip(previous_velocity, velocity))
                self.displacement = tuple(a + b for a, b in zip(self.displacement, step))
                self.horizontal_travel += math.hypot(*step[:2])
                self.vertical_travel += abs(step[2])
        self.previous_motion = (stamp, velocity)

    def reset_reference(self, position):
        self.reference = position
        self.displacement = (0.0, 0.0, 0.0)
        self.horizontal_travel = 0.0
        self.vertical_travel = 0.0
        self.unobserved_motion_sec = 0.0

    def check_position(self, position):
        if self.reference is not None:
            east, north = geodetic_to_local_enu(*position[:2], *self.reference[:2])
            up = position[2] - self.reference[2]
            dx, dy, dz = self.displacement
            horizontal_error = math.hypot(east - dx, north - dy)
            vertical_error = abs(up - dz)
            # Allow some velocity integration error without opening an unbounded
            # position gate as the outage gets longer.
            horizontal_limit = (
                self.horizontal_tolerance + min(self.horizontal_tolerance, 0.25 * self.horizontal_travel)
                + GAP_HORIZONTAL_ERROR_RATE_MPS * self.unobserved_motion_sec
            )
            vertical_limit = (
                self.vertical_tolerance + min(self.vertical_tolerance, 0.25 * self.vertical_travel)
                + GAP_VERTICAL_ERROR_RATE_MPS * self.unobserved_motion_sec
            )
            if not (horizontal_error <= horizontal_limit and vertical_error <= vertical_limit):
                self.reject()
                if self.has_trusted_fix:
                    return "位置与惯导速度不一致（水平 %.2f/%.2f m，高度 %.2f/%.2f m）" % (
                        horizontal_error, horizontal_limit, vertical_error, vertical_limit)

        if self.reference is None:
            self.reset_reference(position)
        self.confirmations = min(self.confirmations + 1, self.confirmation_samples)
        if self.confirmations < self.confirmation_samples:
            return "等待连续 %d 帧可信定位" % self.confirmation_samples

        self.has_trusted_fix = True
        self.reset_reference(position)
        return None


class Deta100Process(Node):
    def __init__(self):
        super().__init__("deta100_process")
        self.declare_parameter("input_topic", "/ins/raw")
        self.declare_parameter("window_size", 10)
        self.declare_parameter("required_gnss_fix", 6)  # DETA100: RTK fixed
        self.declare_parameter("max_status_age_sec", 1.0)
        self.declare_parameter("max_heading_std_deg", 1.0)
        self.declare_parameter("gnss_horizontal_tolerance_m", 0.35)
        self.declare_parameter("gnss_vertical_tolerance_m", 0.5)
        self.declare_parameter("max_gnss_horizontal_std_m", 0.5)
        self.declare_parameter("gnss_confirmation_samples", 3)
        self.declare_parameter("enable_gnss_gap_recovery", True)
        self.declare_parameter("pitch_offset", 0.0)  # calibrated FLU pitch correction, radians
        # Vector from vehicle origin to the INS origin, expressed in vehicle axes.
        self.declare_parameter("ins_to_veh_x", 0.0)
        self.declare_parameter("ins_to_veh_y", 0.0)
        self.declare_parameter("ins_to_veh_z", 0.0)

        self.window_size = max(2, int(self.get_parameter("window_size").value))
        self.required_gnss_fix = int(self.get_parameter("required_gnss_fix").value)
        self.max_status_age_sec = float(self.get_parameter("max_status_age_sec").value)
        max_heading_std_deg = self.get_parameter("max_heading_std_deg").value
        if not math.isfinite(max_heading_std_deg) or max_heading_std_deg < 0.0:
            raise ValueError("max_heading_std_deg must be finite and nonnegative")
        self.max_heading_std_rad = math.radians(max_heading_std_deg)
        horizontal_tolerance = self.get_parameter("gnss_horizontal_tolerance_m").value
        vertical_tolerance = self.get_parameter("gnss_vertical_tolerance_m").value
        self.max_gnss_horizontal_std_m = self.get_parameter("max_gnss_horizontal_std_m").value
        confirmation_samples = self.get_parameter("gnss_confirmation_samples").value
        if not all(math.isfinite(v) and v > 0 for v in (
                horizontal_tolerance, vertical_tolerance, self.max_gnss_horizontal_std_m)):
            raise ValueError("GNSS position tolerances and standard deviation limit must be positive")
        if confirmation_samples < 1:
            raise ValueError("gnss_confirmation_samples must be at least 1")
        self.position_gate = GnssPositionGate(
            horizontal_tolerance, vertical_tolerance, confirmation_samples)
        self.gap_recovery = None
        if self.get_parameter("enable_gnss_gap_recovery").value:
            self.gap_recovery = GnssGapRecovery(max(3, confirmation_samples))
            self.ndt_sub = self.create_subscription(
                PoseStamped, "/ndt_out/ndt_pose", self.on_recovery_ndt, 20)
            self.wheel_sub = self.create_subscription(
                TwistStamped, "/chassis/measured_twist", self.on_recovery_wheel, 20)
        self.pitch_offset = float(self.get_parameter("pitch_offset").value)
        self.lever_x = float(self.get_parameter("ins_to_veh_x").value)
        self.lever_y = float(self.get_parameter("ins_to_veh_y").value)
        self.lever_z = float(self.get_parameter("ins_to_veh_z").value)

        self.sub = self.create_subscription(
            String, str(self.get_parameter("input_topic").value), self.on_raw, 100)
        self.heading_invalid_pub = self.create_publisher(Time, "/ins/heading_invalid", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom_by_imu_gnss", 10)
        self.odom_init_pub = self.create_publisher(Odometry, "/odom_by_imu_gnss_init", 10)
        self.gnss_pub = self.create_publisher(NavSatFix, "/gnss", 10)
        origin_qos = QoSProfile(depth=1)
        origin_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        origin_qos.reliability = ReliabilityPolicy.RELIABLE
        self.gnss_origin_pub = self.create_publisher(NavSatFix, "/gnss_origin", origin_qos)
        self.imu_pub = self.create_publisher(Imu, "/imu/raw_data", 10)

        self.origin = None
        self.samples = {k: deque(maxlen=self.window_size) for k in (
            *ANGLE_KEYS, "ax", "ay", "az", "wx", "wy", "wz")}
        self.altitude_samples = deque(maxlen=self.window_size)
        self.velocity_samples = deque(maxlen=self.window_size)
        self.heading_status = None
        self.heading_status_stamp = None
        self.heading_cleared_stamp = None
        self.heading_std_stamp = None
        self.heading_std_rad = math.nan
        self.heading_invalid_reported = False
        self.last_state_stamp = None
        self.last_error_time = 0.0
        self.last_raw_time = None
        self.last_state_time = None
        self.last_output_time = None
        self.last_prepare_reason = None
        self.last_prepare_log_time = 0.0
        self.gnss_paused = False
        self.ready = False
        self.status_timer = self.create_timer(2.0, self.report_input_status)
        self.get_logger().info(
            "Reading DETA100 status/data from %s; requiring GNSS fix type %d "
            "and a recent MSG_STATUS; running heading standard deviation limit: %.2f deg"
            % (self.get_parameter("input_topic").value, self.required_gnss_fix,
               max_heading_std_deg))
        self.report_preparing("等待 /ins/raw 原始报文")

    def report_preparing(self, reason):
        now = time.monotonic()
        if (reason != self.last_prepare_reason or self.ready or
                now - self.last_prepare_log_time >= 10.0):
            self.get_logger().warning(
                "惯导正在准备中，后处理尚未输出，SLAM静态点云地图暂不可用：" + reason)
            self.last_prepare_log_time = now
        self.last_prepare_reason = reason
        self.ready = False

    def report_input_status(self):
        now = time.monotonic()
        if self.last_raw_time is None or now - self.last_raw_time > 5.0:
            self.report_preparing("未收到近期 /ins/raw 原始报文，请检查惯导连接和解包节点")
        elif self.last_state_time is None or now - self.last_state_time > 5.0:
            self.report_preparing("未收到近期 MSG_SYS_STATE (0x50) 报文")
        elif self.last_output_time is None or now - self.last_output_time > 5.0:
            self.report_preparing(self.last_prepare_reason or "尚未收到满足输出条件的报文")

    def on_raw(self, msg):
        name = None
        try:
            record = json.loads(msg.data)
            self.last_raw_time = time.monotonic()
            name = record.get("msg")
            if name == "MSG_STATUS":
                stamp_sec = float(record["ts"])
                previous_stamp = self.heading_status_stamp
                if math.isfinite(stamp_sec) and (previous_stamp is None or stamp_sec >= previous_stamp):
                    heading_status = int(record["fields"]["FILTER_STATUS"]) & HEADING_INIT_MASK
                    if heading_status == 0 and (self.heading_status != 0 or
                                                stamp_sec - previous_stamp > self.max_status_age_sec):
                        self.heading_cleared_stamp = stamp_sec
                    self.heading_status = heading_status
                    self.heading_status_stamp = stamp_sec
                    self.update_heading_gate(stamp_sec)
                return
            if name == "MSG_EULER_ORIEN_STD_DEV":
                stamp_sec = float(record["ts"])
                if math.isfinite(stamp_sec) and (self.heading_std_stamp is None or
                                                stamp_sec >= self.heading_std_stamp):
                    self.heading_std_stamp = stamp_sec
                    try:
                        self.heading_std_rad = float(record["fields"]["HEADING_STD_DEV"])
                    except (KeyError, ValueError, TypeError, OverflowError):
                        self.heading_std_rad = math.nan
                    if self.heading_status_stamp is not None and stamp_sec >= self.heading_status_stamp:
                        self.update_heading_gate(stamp_sec)
                return
            if name != "MSG_SYS_STATE":
                return
            self.last_state_time = time.monotonic()
            fields = record["fields"]
            self.process_state(fields, float(record["ts"]))
        except (AttributeError, ValueError, TypeError, KeyError, OverflowError) as exc:
            if name == "MSG_SYS_STATE":
                self.reset_motion_window()
            now = time.monotonic()
            if now - self.last_error_time > 2.0:
                self.get_logger().warning("Ignoring malformed DETA100 raw record: %s" % exc)
                self.last_error_time = now

    def heading_issue(self, stamp_sec):
        if self.heading_status:
            return None
        if self.origin is None or not self.max_heading_std_rad:
            return "MSG_STATUS.Filter_status 位2=0：等待设备确认航向"

        # 0x53 normally arrives before 0x56. A sample from before the falling
        # edge could hide a sudden loss of heading quality.
        if (self.heading_std_stamp is not None and
                self.heading_cleared_stamp <= self.heading_std_stamp <= stamp_sec and
                stamp_sec - self.heading_std_stamp <= MAX_HEADING_STD_AGE_SEC):
            if 0.0 <= self.heading_std_rad <= self.max_heading_std_rad:
                return None
            return "MSG_EULER_ORIEN_STD_DEV 航向标准差无效或超限"
        if stamp_sec - self.heading_cleared_stamp < HEADING_STD_PAIR_WAIT_SEC:
            return WAITING_FOR_HEADING_STD
        return "未收到近期 MSG_EULER_ORIEN_STD_DEV 航向标准差"

    def update_heading_gate(self, stamp_sec):
        if (self.heading_status_stamp is None or
                not 0.0 <= stamp_sec - self.heading_status_stamp <= self.max_status_age_sec):
            # A missing status halts output; the planner handles the odometry timeout.
            return "未收到近期 MSG_STATUS 航向状态"
        issue = self.heading_issue(stamp_sec)
        if issue is None:
            self.heading_invalid_reported = False
        elif issue != WAITING_FOR_HEADING_STD and not self.heading_invalid_reported:
            self.heading_invalid_pub.publish(self.stamp_from_seconds(stamp_sec))
            self.heading_invalid_reported = True
        return issue

    def on_recovery_ndt(self, msg):
        stamp = msg.header.stamp
        p, q = msg.pose.position, msg.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        valid = msg.header.frame_id == "map" and math.isfinite(norm) and abs(norm - 1.0) <= 0.01
        seconds = stamp.sec + stamp.nanosec * 1e-9 if valid else 0.0
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.gap_recovery.add_ndt(seconds, (p.x, p.y, p.z, yaw))

    def on_recovery_wheel(self, msg):
        stamp = msg.header.stamp
        seconds = stamp.sec + stamp.nanosec * 1e-9 if msg.header.frame_id == "base_link" else 0.0
        self.gap_recovery.add_wheel(seconds, msg.twist.linear.x, msg.twist.angular.z)

    def process_state(self, f, stamp_sec):
        if not math.isfinite(stamp_sec):
            raise ValueError("non-finite MSG_SYS_STATE timestamp")
        if self.last_state_stamp is not None:
            if stamp_sec <= self.last_state_stamp:
                return
            if stamp_sec - self.last_state_stamp > MAX_MOTION_GAP_SEC:
                self.reset_motion_window()
        self.last_state_stamp = stamp_sec

        system_status = int(f["SYSTEM_STATUS"]) & 0xFFFF
        filter_status = int(f["FILTER_STATUS"]) & 0xFFFF
        gnss_fix = (filter_status >> 4) & 0xF

        # Manual V2.0: System_status bits 0..15 are failures/alarms. Match the
        # old process's strict policy: suppress output whenever any is asserted.
        reasons = []
        if system_status:
            names = [name for bit, name in enumerate(SYSTEM_STATUS_NAMES)
                     if system_status & (1 << bit)]
            reasons.append("SYSTEM_STATUS=0x%04X（%s）" % (system_status, "、".join(names)))
        if not filter_status & 0x0001:
            reasons.append("MSG_SYS_STATE.Filter_status 位0=0：姿态尚未初始化")
        if not filter_status & 0x0002:
            reasons.append("MSG_SYS_STATE.Filter_status 位1=0：导航滤波器尚未初始化")
        heading_issue = self.update_heading_gate(stamp_sec)
        if heading_issue == WAITING_FOR_HEADING_STD and not reasons:
            return
        if heading_issue:
            reasons.append(heading_issue)

        if reasons:
            self.reset_motion_window()
            self.report_preparing("；".join(reasons))
            return

        # MSG_SYS_STATE reports geodetic latitude/longitude in radians and
        # heading in radians clockwise from north (NED), with FRD body axes.
        # R_ENU_FLU = R_ENU_NED * R_NED_FRD * R_FRD_FLU gives
        # (roll, -pitch, pi/2-heading). Vectors also require Y/Z sign flips.
        # Only 0x50 is used here: do not merge identically named, gravity-removed
        # fields from MSG_BODY_ACCELERATION (0x62) into this specific force.
        roll = float(f["ROLL"])
        pitch = -float(f["PITCH"])
        heading = float(f["HEADING"])
        vn, ve, vd = (float(f[k]) for k in (
            "VELOCITY_NORTH", "VELOCITY_EAST", "VELOCITY_DOWN"))
        ax, ay, az = (float(f[k]) for k in (
            "BODY_ACCELERATION_X", "BODY_ACCELERATION_Y", "BODY_ACCELERATION_Z"))
        wx, wy, wz = (float(f[k]) for k in (
            "ANGULAR_VELOCITY_X", "ANGULAR_VELOCITY_Y", "ANGULAR_VELOCITY_Z"))
        ay, az = -ay, -az
        wy, wz = -wy, -wz
        values = (roll, pitch, heading, vn, ve, vd, ax, ay, az, wx, wy, wz)
        if not all(math.isfinite(v) for v in values):
            self.reset_motion_window()
            self.report_preparing("MSG_SYS_STATE 含非有限数值，无法发布后处理结果")
            return

        yaw = normalize_angle(math.pi / 2.0 - heading)
        self.position_gate.observe_motion(stamp_sec, (ve, vn, -vd))
        position, gnss_issue = self.check_gnss(f, gnss_fix, stamp_sec, yaw)
        if gnss_issue:
            self.velocity_samples.clear()
            self.report_gnss_wait(gnss_issue)
            if self.origin is None:
                return

        for key, value in zip(self.samples, (roll, pitch, yaw, ax, ay, az, wx, wy, wz)):
            self.samples[key].append(value)
        try:
            means = {key: (angular_mean(values) if key in ANGLE_KEYS
                           else statistics.fmean(values))
                     for key, values in self.samples.items()}
        except ValueError:
            self.report_preparing("IMU角度窗口方向不确定，暂停输出直至窗口恢复一致")
            return

        stamp = self.stamp_from_seconds(stamp_sec)
        if self.origin is None:
            latitude, longitude, altitude = position
            self.origin = (latitude, longitude, altitude, yaw)
            origin_fix = NavSatFix()
            origin_fix.header.stamp = stamp
            origin_fix.header.frame_id = "ENU"
            origin_fix.status.status = NavSatStatus.STATUS_FIX
            origin_fix.latitude = math.degrees(latitude)
            origin_fix.longitude = math.degrees(longitude)
            origin_fix.altitude = altitude
            self.gnss_origin_pub.publish(origin_fix)

        if position is not None:
            self.altitude_samples.append(position[2])
        altitude = statistics.fmean(self.altitude_samples)
        local_z = altitude - self.origin[2]
        self.publish_imu(stamp, means, local_z)
        self.last_output_time = time.monotonic()
        if position is not None:
            self.velocity_samples.append((vn, ve, vd))
            means.update(zip(("vn", "ve", "vd"),
                             map(statistics.fmean, zip(*self.velocity_samples))))
            self.publish_position(stamp, position, altitude, yaw, means)
            if self.gap_recovery is not None:
                self.gap_recovery.accept(stamp_sec, position, yaw)
        if not self.ready:
            self.get_logger().info("惯导后处理已开始输出 /imu/raw_data")
            self.ready = True
            self.last_prepare_reason = None

    def reset_motion_window(self):
        self.position_gate.interrupt()
        if self.gap_recovery is not None:
            self.gap_recovery.reset_candidate()
        self.velocity_samples.clear()
        for values in self.samples.values():
            values.clear()

    def reject_gnss(self):
        self.position_gate.reject()
        if self.gap_recovery is not None:
            self.gap_recovery.reset_candidate()

    def check_gnss(self, fields, gnss_fix, stamp, yaw):
        if gnss_fix != self.required_gnss_fix:
            self.reject_gnss()
            return None, "GNSS定位状态=%d，要求=%d" % (gnss_fix, self.required_gnss_fix)
        try:
            position = tuple(float(fields[k]) for k in ("LATITUDE", "LONGITUDE", "HEIGHT"))
            sigmas = [float(fields[k]) for k in ("LATITUDE_STD_DEV", "LONGITUDE_STD_DEV")
                      if k in fields]
        except (ValueError, TypeError, KeyError, OverflowError):
            self.reject_gnss()
            return None, "位置或精度字段缺失或无效"
        latitude, longitude, _ = position
        if (not all(math.isfinite(v) for v in position) or
                abs(latitude) > math.pi / 2 or abs(longitude) > math.pi):
            self.reject_gnss()
            return None, "位置字段超出有效范围"
        if (any(not math.isfinite(v) or v < 0 for v in sigmas) or
                math.hypot(*sigmas) > self.max_gnss_horizontal_std_m):
            self.reject_gnss()
            return None, "GNSS水平位置标准差无效或超限"
        gate = self.position_gate
        issue = gate.check_position(position)
        recovery = self.gap_recovery
        if recovery is not None:
            if (issue and not gate.confirmations and recovery.anchor is not None and
                    gate.unobserved_motion_sec >= SPARSE_MOTION_INTERVAL_SEC):
                anchor = recovery.anchor[1]
                east, north = geodetic_to_local_enu(*position[:2], *anchor[:2])
                offset = (east, north, position[2] - anchor[2])
                if recovery.confirm(stamp, offset, yaw, min(2.0 * gate.horizontal_tolerance, 0.70),
                                    gate.vertical_tolerance):
                    gate.reset_reference(position)
                    gate.confirmations = gate.confirmation_samples
                    self.altitude_samples.clear()
                    self.get_logger().info("断流后 NDT 和底盘轮速确认位移，恢复 GNSS 和惯导里程计")
                    return position, None
            else:
                recovery.reset_candidate()
        return (None, issue) if issue else (position, None)

    def report_gnss_wait(self, reason):
        if self.origin is None:
            self.report_preparing(reason)
            return
        self.gnss_paused = True
        self.get_logger().warning(
            "GNSS定位暂停，继续输出有效IMU：" + reason, throttle_duration_sec=5.0)

    def publish_position(self, stamp, position, altitude, yaw, means):
        latitude, longitude, _ = position
        yaw0 = self.origin[3]
        east, north = geodetic_to_local_enu(
            latitude, longitude, self.origin[0], self.origin[1])

        # Correct the INS antenna/origin lever arm as the legacy node does.
        # The change in lever-arm projection is relative to the initial pose,
        # so the first valid output remains at (0, 0).
        cur_lx = self.lever_x * math.cos(yaw) - self.lever_y * math.sin(yaw)
        cur_ly = self.lever_x * math.sin(yaw) + self.lever_y * math.cos(yaw)
        ref_lx = self.lever_x * math.cos(yaw0) - self.lever_y * math.sin(yaw0)
        ref_ly = self.lever_x * math.sin(yaw0) + self.lever_y * math.cos(yaw0)
        vehicle_east = east - (cur_lx - ref_lx)
        vehicle_north = north - (cur_ly - ref_ly)
        local_z = altitude - self.origin[2]
        self.publish_odometry(stamp, yaw, vehicle_east, vehicle_north, local_z, yaw0, means)
        self.publish_gnss(stamp, latitude, longitude, altitude)
        if self.gnss_paused:
            self.get_logger().info("GNSS定位恢复，继续输出 /gnss 和惯导里程计")
            self.gnss_paused = False

    @staticmethod
    def stamp_from_seconds(seconds):
        stamp = Time()
        stamp.sec = math.floor(seconds)
        stamp.nanosec = int(round((seconds - stamp.sec) * 1e9))
        if stamp.nanosec >= 1_000_000_000:
            stamp.sec += 1
            stamp.nanosec -= 1_000_000_000
        return stamp

    def publish_imu(self, stamp, m, local_z):
        out = Imu()
        out.header.stamp = stamp
        out.header.frame_id = "imu_link"  # FLU; imu_gnss remains the physical FRD frame
        q = quaternion_from_rpy(m["roll"], m["pitch"] + self.pitch_offset, m["yaw"])
        out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = q
        out.linear_acceleration.x = m["ax"]
        out.linear_acceleration.y = m["ay"]
        out.linear_acceleration.z = m["az"]
        out.angular_velocity.x = m["wx"]
        out.angular_velocity.y = m["wy"]
        out.angular_velocity.z = m["wz"]

        for axis, key in zip((0, 4, 8), ("roll", "pitch", "yaw")):
            values = self.samples[key]
            # Wrap residuals before estimating rad^2 variance at the +/-pi seam.
            residuals = [normalize_angle(v - m[key]) for v in values]
            variance = statistics.variance(residuals) if len(values) > 1 else 0.0
            out.orientation_covariance[axis] = variance
        for axis in (0, 4, 8):
            out.linear_acceleration_covariance[axis] = 0.0
            out.angular_velocity_covariance[axis] = 0.0

        # Preserve legacy project's custom use of angular_velocity_covariance.
        r, p, y = m["roll"], m["pitch"] + self.pitch_offset, m["yaw"]
        out.angular_velocity_covariance[0] = local_z
        out.angular_velocity_covariance[1] = math.degrees(r)
        out.angular_velocity_covariance[2] = math.degrees(p)
        out.angular_velocity_covariance[3] = math.degrees(y)
        out.angular_velocity_covariance[4] = r
        out.angular_velocity_covariance[5] = p
        out.angular_velocity_covariance[6] = y
        self.imu_pub.publish(out)

    def publish_odometry(self, stamp, yaw, east, north, z, yaw0, m):
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = "odom"
        out.child_frame_id = "veh"
        out.pose.pose.position.x = east
        out.pose.pose.position.y = north
        out.pose.pose.position.z = z - self.lever_z
        q = quaternion_from_rpy(0.0, 0.0, yaw)
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = q[0], q[1]
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = q[2], q[3]
        out.twist.twist.linear.x = math.hypot(m["vn"], m["ve"])
        out.twist.twist.linear.y = 0.0
        out.twist.twist.linear.z = -m["vd"]
        out.twist.twist.angular.x = m["wx"]
        out.twist.twist.angular.y = m["wy"]
        out.twist.twist.angular.z = m["wz"]
        self.odom_pub.publish(out)

        local = Odometry()
        local.header.stamp = stamp
        local.header.frame_id = "odom"
        local.child_frame_id = "veh"
        c, s = math.cos(yaw0), math.sin(yaw0)
        local.pose.pose.position.x = east * c + north * s
        local.pose.pose.position.y = -east * s + north * c
        local.pose.pose.position.z = z - self.lever_z
        q0 = quaternion_from_rpy(0.0, 0.0, normalize_angle(yaw - yaw0))
        local.pose.pose.orientation.x, local.pose.pose.orientation.y = q0[0], q0[1]
        local.pose.pose.orientation.z, local.pose.pose.orientation.w = q0[2], q0[3]
        local.twist = out.twist
        self.odom_init_pub.publish(local)

    def publish_gnss(self, stamp, latitude, longitude, altitude):
        out = NavSatFix()
        out.header.stamp = stamp
        out.header.frame_id = "ENU"
        out.status.status = NavSatStatus.STATUS_FIX
        out.status.service = NavSatStatus.SERVICE_COMPASS
        out.latitude = math.degrees(latitude)
        out.longitude = math.degrees(longitude)
        out.altitude = altitude
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.gnss_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Deta100Process()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
