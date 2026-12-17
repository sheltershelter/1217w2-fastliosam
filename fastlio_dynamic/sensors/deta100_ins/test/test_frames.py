"""坐标转换回归测试；source /opt/ros/humble/setup.bash 后运行 pytest。"""
import math
from types import SimpleNamespace
import unittest

from builtin_interfaces.msg import Time

from deta100_ins.frames import body_to_flu, orientation_to_enu, world_to_body
from deta100_ins.node import Deta100InsNode


def euler_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rotation(q):
    x, y, z, w = q
    return ((1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
            (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
            (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)))


class Publisher:
    def __init__(self):
        self.last = None

    def publish(self, message):
        self.last = message


class OfflineNode:
    """使用真实 ROS 消息及节点方法，不启动网络或 ROS 节点。"""
    def __init__(self):
        self.state = {}
        self._orientation = None
        self._specific_force = None
        self.device_body_frame = 'frd'
        self.count = 0
        self.published = {}
        self.frame_id = self.child_frame_id = 'imu_link'
        self.world_frame_id = 'map'
        self.pub_bytes = Publisher()
        self.pub_raw = Publisher()
        self.pub_imu = Publisher()
        self.pub_odom = Publisher()
        self.pub_pose = Publisher()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time()))

    def get_logger(self):
        return SimpleNamespace(info=lambda message: None)

    def get_parameter(self, name):
        # Disable terminal logging when exercising the node methods offline.
        return SimpleNamespace(value=False)


for method in ('on_frame', '_bump', '_quat', '_vec', '_ang', '_acc', '_pos', '_vel'):
    setattr(OfflineNode, method, getattr(Deta100InsNode, method))


def feed(node, name, fields):
    node.on_frame(name, [(k, v, '') for k, v in fields.items()], b'\xfc\x41')


class FrameTests(unittest.TestCase):
    def assert_vector(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=10)

    def test_cardinal_directions_and_body_velocity(self):
        # 北、东、南、西：水平时 Z 轴在 ENU 中向上。
        for heading, forward in ((0, (0, 1, 0)), (90, (1, 0, 0)),
                                 (180, (0, -1, 0)), (270, (-1, 0, 0))):
            q = orientation_to_enu(euler_quaternion(0, 0, math.radians(heading)), 'frd')
            matrix = rotation(q)
            self.assert_vector([row[0] for row in matrix], forward)
            self.assert_vector([row[2] for row in matrix], (0, 0, 1))
            self.assert_vector(world_to_body(forward, q), (1, 0, 0))

    def test_tilted_attitudes_against_matrix_basis_change(self):
        for convention in ('frd', 'flu'):
            for angles in ((.3, -.4, 1.2), (-1.2, .7, -2.4), (.4, 1.5, 3.0)):
                q = euler_quaternion(*angles)
                source = rotation(q)
                # 独立矩阵变换：N/E 行交换，D 行取反；FRD 的 Y/Z 列取反。
                target = [list(source[1]), list(source[0]), [-v for v in source[2]]]
                if convention == 'frd':
                    target = [[row[0], -row[1], -row[2]] for row in target]
                actual = rotation(orientation_to_enu(tuple(2*v for v in q), convention))
                for a, b in zip(actual, target):
                    self.assert_vector(a, b)
        self.assert_vector(body_to_flu((1, 2, 3), 'frd'), (1, -2, -3))
        self.assert_vector(body_to_flu((1, 2, 3), 'flu'), (1, 2, 3))

    def test_invalid_quaternion(self):
        for q in ((0, 0, 0, 0), (float('nan'), 0, 0, 1)):
            with self.assertRaises(ValueError):
                orientation_to_enu(q, 'frd')

    def test_ros_outputs_and_interleaved_frames(self):
        node = OfflineNode()
        feed(node, 'MSG_INS_GPS', dict(LOCATION_N=1.0, LOCATION_E=2.0, LOCATION_D=3.0,
                                     VELOCITY_N=4.0, VELOCITY_E=0.0, VELOCITY_D=0.0))
        self.assertIsNone(node._quat())
        self.assertEqual(node.pub_odom.last.twist.twist.linear.x, 0.0)
        feed(node, 'MSG_AHRS', dict(Q1=1.0, Q2=0.0, Q3=0.0, Q4=0.0,
                                  ROLL_SPEED=1.0, PITCH_SPEED=2.0, HEADING_SPEED=3.0))
        feed(node, 'MSG_RAW_SENSORS', dict(ACCELEROMETER_X=0.0, ACCELEROMETER_Y=0.0,
                                         ACCELEROMETER_Z=-9.81))
        for q in (node.pub_imu.last.orientation, node.pub_pose.last.pose.orientation,
                  node.pub_odom.last.pose.pose.orientation):
            matrix = rotation((q.x, q.y, q.z, q.w))
            self.assert_vector([row[0] for row in matrix], (0, 1, 0))
        imu = node.pub_imu.last
        self.assert_vector((imu.angular_velocity.x, imu.angular_velocity.y,
                            imu.angular_velocity.z), (1, -2, -3))
        self.assertAlmostEqual(imu.linear_acceleration.z, 9.81)
        v = node.pub_odom.last.twist.twist.linear
        self.assert_vector((v.x, v.y, v.z), (4, 0, 0))
        p = node.pub_pose.last.pose.position
        self.assert_vector((p.x, p.y, p.z), (2, 1, -3))
        # 东向更新覆盖北向，不能混入旧报文的 Q4。
        s = math.sqrt(.5)
        feed(node, 'MSG_QUAT_ORIEN', dict(Q0=s, Q1=0.0, Q2=0.0, Q3=s))
        self.assert_vector([row[0] for row in rotation(node._quat())], (1, 0, 0))
        before = node._quat()
        feed(node, 'MSG_AHRS', dict(Q1=0.7, Q2=0.2, Q3=0.3))
        self.assertEqual(node._quat(), before)
        feed(node, 'OTHER', dict(Q0=1.0, Q1=1.0, Q2=1.0, Q3=1.0))
        self.assertEqual(node._quat(), before)
        feed(node, 'UKF_QUAT', dict(Q0=1.0, Q1=0.0, Q2=0.0, Q3=0.0))
        self.assert_vector([row[0] for row in rotation(node._quat())], (0, 1, 0))
        # 原始字段和字节保留设备值。
        import json
        self.assertEqual(json.loads(node.pub_raw.last.data)['fields']['Q0'], 1.0)
        self.assertEqual(bytes(node.pub_bytes.last.data), b'\xfc\x41')

    def test_acceleration_sources_do_not_mix_specific_force_and_gravity_removed(self):
        node = OfflineNode()
        feed(node, 'MSG_AHRS', dict(Q1=1.0, Q2=0.0, Q3=0.0, Q4=0.0))
        self.assertIsNone(node._acc())
        self.assertEqual(node.pub_imu.last.linear_acceleration_covariance[0], -1.0)
        for source, fields in (
                ('MSG_RAW_SENSORS', dict(ACCELEROMETER_X=0.1, ACCELEROMETER_Y=0.2,
                                         ACCELEROMETER_Z=-9.81)),
                ('MSG_IMU', dict(ACCEL_X=0.1, ACCEL_Y=0.2, ACCEL_Z=-9.81)),
                ('IMU_ACCEL', dict(ACCEL_X=0.1, ACCEL_Y=0.2, ACCEL_Z=-9.81))):
            feed(node, source, fields)
            for name in ('MSG_BODY_ACCELERATION', 'MSG_SYS_STATE'):
                feed(node, name, dict(BODY_ACCELERATION_X=0.0, BODY_ACCELERATION_Y=0.0,
                                      BODY_ACCELERATION_Z=0.0))
                self.assert_vector(node._acc(), (0.1, -0.2, 9.81))
                acceleration = node.pub_imu.last.linear_acceleration
                self.assert_vector((acceleration.x, acceleration.y, acceleration.z),
                                   (0.1, -0.2, 9.81))
                self.assertGreater(node.pub_imu.last.linear_acceleration_covariance[0], 0)
            incomplete = {k: v for k, v in fields.items() if not k.endswith('_Z')}
            feed(node, source, incomplete)
            self.assert_vector(node._acc(), (0.1, -0.2, 9.81))


if __name__ == '__main__':
    unittest.main()
