# -*- coding: utf-8 -*-
"""DETA100 惯导 ROS2 节点。

把 GCAN-212 数据 -> FDILink 帧 -> 解码, 发布成标准 ROS2 话题:

    <prefix>/bytes       std_msgs/UInt8MultiArray   原始 FDILink 帧(逐字节, 含 CRC)
    <prefix>/raw         std_msgs/String             全部字段(JSON)
    <prefix>/imu         sensor_msgs/Imu             姿态 + 角速度 + 比力
    <prefix>/odometry    nav_msgs/Odometry           位置 + 速度(NED->ENU)
    <prefix>/pose        geometry_msgs/PoseStamped   位置 + 姿态

所有参数都可以用 ROS2 参数改, 见 config/params.yaml。
"""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String, UInt8MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

from .gcan import GcanClient, GcanUdpReceiver, FrameSource, STREAM_GAP_SEC
from .frames import body_to_flu, orientation_to_enu, world_to_body


def ned_to_enu(north, east, down):
    """NED(北东地) -> ENU(东北上), ROS 用的就是 ENU"""
    return (east, north, -down)


class Deta100InsNode(Node):
    def __init__(self, overrides=None):
        super().__init__("deta100_ins")

        # ---------------- 参数 ----------------
        self.declare_parameter("host", "192.168.1.10")
        self.declare_parameter("port", 4001)
        self.declare_parameter("transport", "tcp")
        self.declare_parameter("mode", "fdilink")          # fdilink / fdi_can / auto
        self.declare_parameter("endian", "little")         # fdi_can 模式的字节序
        self.declare_parameter("topic_prefix", "/ins")
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("child_frame_id", "imu_link")
        self.declare_parameter("world_frame_id", "map")
        self.declare_parameter("device_body_frame", "frd")  # 源机体轴向: frd / flu
        self.declare_parameter("publish_bytes", True)
        self.declare_parameter("publish_raw", True)
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("publish_odometry", True)
        self.declare_parameter("publish_pose", True)
        self.declare_parameter("log_gps_heading", False)
        self.declare_parameter("log_imu", False)
        self.declare_parameter("log_imu_interval_sec", 1.0)
        self.declare_parameter("qos_depth", 200)
        self.declare_parameter("qos_reliability", "reliable")   # reliable / best_effort
        self.declare_parameter("reconnect_interval", 2.0)

        # 命令行传的参数覆盖 ROS 参数(命令行优先级更高)
        for k, v in (overrides or {}).items():
            if v is None:
                continue
            try:
                if self.has_parameter(k):
                    self.get_parameter(k).value = v
            except Exception:
                pass

        g = lambda n: self.get_parameter(n).value
        self.host = g("host")
        self.port = int(g("port"))
        transport = g("transport")
        self.mode = g("mode")
        self.endian = g("endian")
        prefix = g("topic_prefix").rstrip("/")
        self.frame_id = g("frame_id")
        self.child_frame_id = g("child_frame_id")
        self.world_frame_id = g("world_frame_id")
        self.device_body_frame = g("device_body_frame")
        if self.device_body_frame not in ("frd", "flu"):
            raise ValueError("device_body_frame 必须为 frd 或 flu")

        rel = ReliabilityPolicy.RELIABLE if g("qos_reliability") == "reliable" \
            else ReliabilityPolicy.BEST_EFFORT
        qos = QoSProfile(depth=int(g("qos_depth")), reliability=rel,
                         history=HistoryPolicy.KEEP_LAST)

        self.pub_bytes = self.create_publisher(
            UInt8MultiArray, prefix + "/bytes", qos) if g("publish_bytes") else None
        self.pub_raw = self.create_publisher(
            String, prefix + "/raw", qos) if g("publish_raw") else None
        self.pub_imu = self.create_publisher(
            Imu, prefix + "/imu", qos) if g("publish_imu") else None
        self.pub_odom = self.create_publisher(
            Odometry, prefix + "/odometry", qos) if g("publish_odometry") else None
        self.pub_pose = self.create_publisher(
            PoseStamped, prefix + "/pose", qos) if g("publish_pose") else None

        # ---------------- 数据源 ----------------
        if transport == "udp":
            self.client = GcanUdpReceiver(self.host, self.port, logger=self.get_logger().info)
        elif transport == "tcp":
            self.client = GcanClient(self.host, self.port,
                                     reconnect_interval=float(g("reconnect_interval")),
                                     logger=self.get_logger().info)
        else:
            raise ValueError("transport 必须为 tcp 或 udp")
        self.src = FrameSource(self.mode, self.endian)
        self.count = 0
        self.published = {}
        self.state = {}
        self._orientation = None  # 源机体系 -> NED，分量顺序 x, y, z, w
        self._specific_force = None  # 单帧原始加速度计比力，不与去重力加速度混用
        self._last_imu_log_time = 0.0

        self.get_logger().info(
            "DETA100 节点启动: %s %s:%d  mode=%s  话题前缀=%s"
            % (transport, self.host, self.port, self.mode, prefix))

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self, timeout=3.0):
        """停掉后台读帧线程(必须在 destroy_node / rclpy.shutdown 之前调用,
        否则线程还在 publish, 会刷一屏 'publisher's context is invalid')"""
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout)
        return not self._thread.is_alive()

    # ------------------------------------------------------------------
    def _bump(self, topic):
        self.published[topic] = self.published.get(topic, 0) + 1

    def _run(self):
        """后台线程: 读网口 -> 解帧 -> 发话题"""
        last_state_frame = None
        try:
            for unit in self.client.units(stop_event=self._stop):
                if self._stop.is_set():
                    break
                for name, fields, raw in self.src.feed_unit(unit):
                    if self._stop.is_set():
                        return
                    frame_at = time.monotonic()
                    if name == "MSG_SYS_STATE":
                        units = self.client.status["units"]
                        crc_failures = self.src.asm.stats["crc_fail"]
                        if last_state_frame is not None:
                            last_at, last_units, last_crc = last_state_frame
                            if frame_at - last_at >= STREAM_GAP_SEC:
                                self.get_logger().warning(
                                    "DETA100 MSG_SYS_STATE decode gap %.3fs (CAN units=%d, CRC failures=%d)"
                                    % (frame_at - last_at, units - last_units, crc_failures - last_crc))
                        last_state_frame = (frame_at, units, crc_failures)
                    try:
                        self.on_frame(name, fields, raw)
                        processing_time = time.monotonic() - frame_at
                        if processing_time >= STREAM_GAP_SEC:
                            self.get_logger().warning(
                                "DETA100 frame processing/publish took %.3fs (message=%s)"
                                % (processing_time, name))
                    except Exception as e:        # 别让一帧坏数据把线程干掉
                        msg = str(e)
                        if "context is invalid" in msg:
                            return              # context 已经关了, 安静退出
                        try:
                            self.get_logger().error("处理帧出错: %s" % msg)
                        except Exception:
                            pass
        except Exception:
            pass

    # ------------------------------------------------------------------
    def on_frame(self, name, fields, raw):
        now = self.get_clock().now().to_msg()
        fd = dict((n, v) for n, v, _ in fields)
        if name == "MSG_SYS_STATE" and self.get_parameter("log_gps_heading").value:
            latitude = float(fd["LATITUDE"])
            longitude = float(fd["LONGITUDE"])
            height = float(fd["HEIGHT"])
            heading = float(fd["HEADING"])
            if all(math.isfinite(value) for value in
                   (latitude, longitude, height, heading)):
                self.get_logger().info(
                    "GPS: lat=%.8f° lon=%.8f° height=%.3f m; "
                    "heading=%.2f° (北为0°、顺时针为正)" % (
                        math.degrees(latitude), math.degrees(longitude), height,
                        math.degrees(heading) % 360.0,
                    )
                )
        # 从当前完整报文更新姿态，避免不同报文的同名 Q 字段相互覆盖。
        # MSG_AHRS: Q1 Q2 Q3 Q4 = w x y z
        # MSG_QUAT_ORIEN / UKF_QUAT: Q0 Q1 Q2 Q3 = w x y z
        if name == "MSG_AHRS" and all(k in fd for k in ("Q1", "Q2", "Q3", "Q4")):
            self._orientation = (fd["Q2"], fd["Q3"], fd["Q4"], fd["Q1"])
        elif name in ("MSG_QUAT_ORIEN", "UKF_QUAT") and all(
                k in fd for k in ("Q0", "Q1", "Q2", "Q3")):
            self._orientation = (fd["Q1"], fd["Q2"], fd["Q3"], fd["Q0"])
        # Imu.linear_acceleration 使用加速度计比力。0x62 的 BODY_ACCELERATION_*
        # 实测已去重力，且与 0x50 的同名字段含义不同，不能从共享 state 取用。
        acceleration_keys = None
        if name == "MSG_RAW_SENSORS":
            acceleration_keys = ("ACCELEROMETER_X", "ACCELEROMETER_Y", "ACCELEROMETER_Z")
        elif name in ("MSG_IMU", "IMU_ACCEL"):
            acceleration_keys = ("ACCEL_X", "ACCEL_Y", "ACCEL_Z")
        if acceleration_keys is not None and all(k in fd for k in acceleration_keys):
            self._specific_force = tuple(fd[k] for k in acceleration_keys)
        # 记住最近一帧的字段(跨报文取用: 位置来自 0x42, 姿态来自 0x41/0x64 ...)
        self.state.update(fd)
        self.state["_last_msg"] = name

        if self.pub_bytes is not None:
            m = UInt8MultiArray()
            m.data = list(raw)
            self.pub_bytes.publish(m)
            self._bump("bytes")

        if self.pub_raw is not None:
            s = String()
            s.data = json.dumps({
                "ts": now.sec + now.nanosec * 1e-9,
                "cmd": raw[1] if len(raw) > 1 else -1,
                "msg": name,
                "fields": fd,
                "units": dict((n, u) for n, _, u in fields),
            }, ensure_ascii=False)
            self.pub_raw.publish(s)
            self._bump("raw")

        quat = self._quat()
        if self.pub_imu is not None and quat is not None:
            m = Imu()
            m.header.stamp = now
            m.header.frame_id = self.frame_id
            x, y, z, w = quat
            m.orientation.x, m.orientation.y, m.orientation.z = x, y, z
            m.orientation.w = w
            m.orientation_covariance[0] = 1e-8
            m.orientation_covariance[4] = 1e-8
            m.orientation_covariance[8] = 1e-8
            ang = self._ang()
            if ang:
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = ang
            m.angular_velocity_covariance[0] = 1e-6
            m.angular_velocity_covariance[4] = 1e-6
            m.angular_velocity_covariance[8] = 1e-6
            acc = self._acc()
            if acc:
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
            m.linear_acceleration_covariance[0] = 1e-4
            m.linear_acceleration_covariance[4] = 1e-4
            m.linear_acceleration_covariance[8] = 1e-4
            if acc is None:
                m.linear_acceleration_covariance[0] = -1.0  # 尚无原始加速度计数据
            self.pub_imu.publish(m)
            self._bump("imu")

        if self.get_parameter("log_imu").value:
            now_monotonic = time.monotonic()
            interval = max(
                0.0, float(self.get_parameter("log_imu_interval_sec").value)
            )
            if now_monotonic - self._last_imu_log_time >= interval:
                self._last_imu_log_time = now_monotonic
                ang = self._ang()
                acc = self._acc()
                orientation = (
                    "(%.4f, %.4f, %.4f, %.4f)" % quat if quat is not None
                    else "unavailable"
                )
                angular_velocity = (
                    "(%.4f, %.4f, %.4f)" % ang if ang is not None
                    else "unavailable"
                )
                linear_acceleration = (
                    "(%.4f, %.4f, %.4f)" % acc if acc is not None
                    else "unavailable"
                )
                self.get_logger().info(
                    "IMU (FLU): orientation_xyzw=%s; angular_velocity=%s rad/s; "
                    "linear_acceleration=%s m/s^2" % (
                        orientation, angular_velocity, linear_acceleration
                    )
                )

        pos = self._pos()
        if pos is not None:
            px, py, pz = pos
            # Odometry.twist 按消息约定使用 child_frame_id (FLU)，不是 ENU。
            velocity = world_to_body(self._vel(), quat) if quat is not None else (0.0, 0.0, 0.0)
            vx, vy, vz = velocity
            if self.pub_odom is not None:
                o = Odometry()
                o.header.stamp = now
                o.header.frame_id = self.world_frame_id
                o.child_frame_id = self.child_frame_id
                if quat:
                    x, y, z, w = quat
                    o.pose.pose.orientation.x = x
                    o.pose.pose.orientation.y = y
                    o.pose.pose.orientation.z = z
                    o.pose.pose.orientation.w = w
                o.pose.pose.position.x = px
                o.pose.pose.position.y = py
                o.pose.pose.position.z = pz
                o.pose.covariance[0] = 0.25
                o.pose.covariance[7] = 0.25
                o.pose.covariance[35] = 0.06
                o.twist.twist.linear.x = vx
                o.twist.twist.linear.y = vy
                o.twist.twist.linear.z = vz
                if self._ang():
                    o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = self._ang()
                o.twist.covariance[0] = 0.01
                o.twist.covariance[7] = 0.01
                o.twist.covariance[35] = 0.01
                self.pub_odom.publish(o)
                self._bump("odometry")

            if self.pub_pose is not None:
                p = PoseStamped()
                p.header.stamp = now
                p.header.frame_id = self.world_frame_id
                p.pose.position.x = px
                p.pose.position.y = py
                p.pose.position.z = pz
                if quat:
                    x, y, z, w = quat
                    p.pose.orientation.x = x
                    p.pose.orientation.y = y
                    p.pose.orientation.z = z
                    p.pose.orientation.w = w
                self.pub_pose.publish(p)
                self._bump("pose")

        self.count += 1
        if self.count % 1000 == 0:
            self.get_logger().info("已处理 %d 帧" % self.count)

    # ------------------------------------------------------------------
    # 四元数取自最近一帧完整姿态，其余字段取自跨报文缓存。
    def _last(self, keys):
        """按优先级取最近一次出现的字段(取不到返回 None)"""
        for k in keys:
            if k in self.state:
                return self.state[k]
        return None

    def _vec(self, keys):
        """取一组字段, 凑齐 3 个才返回"""
        vals = []
        for k in keys:
            if k not in self.state:
                return None
            vals.append(self.state[k])
        return tuple(vals) if len(vals) == 3 else None

    def _quat(self):
        """返回 FLU 机体系相对 ENU 世界系的姿态 (x, y, z, w)。"""
        if self._orientation is None:
            return None
        return orientation_to_enu(self._orientation, self.device_body_frame)

    def _ang(self):
        vector = self._vec(("ROLL_SPEED", "PITCH_SPEED", "HEADING_SPEED"))
        return body_to_flu(vector, self.device_body_frame) if vector is not None else None

    def _acc(self):
        vector = self._specific_force
        return body_to_flu(vector, self.device_body_frame) if vector is not None else None

    def _pos(self):
        n = self._vec(("LOCATION_N", "LOCATION_E", "LOCATION_D"))
        if not n:
            return None
        return ned_to_enu(n[0], n[1], n[2])

    def _vel(self):
        n = self._vec(("VELOCITY_N", "VELOCITY_E", "VELOCITY_D"))
        if not n:
            return (0.0, 0.0, 0.0)
        return ned_to_enu(n[0], n[1], n[2])


def main(args=None):
    rclpy.init(args=args)
    node = Deta100InsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()                    # 先停读帧线程, 再销毁节点(否则会刷 context is invalid)
        if rclpy.ok():
            node.get_logger().info("共处理 %d 帧, 各话题发布数: %s"
                                   % (node.count, node.published))
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
