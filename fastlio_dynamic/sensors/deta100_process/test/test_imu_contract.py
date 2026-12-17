"""Exercise production postprocessing without starting ROS nodes or hardware."""
import json
import math
import unittest
from collections import deque
from types import SimpleNamespace

from std_msgs.msg import String
from deta100_process.node import ANGLE_KEYS, EARTH_RADIUS_M, Deta100Process, GnssPositionGate
from deta100_process.recovery import GnssGapRecovery


class Sink:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)

    @property
    def last(self):
        return self.messages[-1] if self.messages else None


class Probe:
    def __init__(self, confirmation_samples=1):
        self.required_gnss_fix, self.max_status_age_sec = 6, 1.0
        self.max_gnss_horizontal_std_m = 0.5
        self.position_gate = GnssPositionGate(0.35, 0.5, confirmation_samples)
        self.gap_recovery = None
        self.pitch_offset = self.lever_x = self.lever_y = self.lever_z = 0.0
        self.origin = None
        self.samples = {k: deque(maxlen=10) for k in (
            *ANGLE_KEYS, 'ax', 'ay', 'az', 'wx', 'wy', 'wz')}
        self.altitude_samples = deque(maxlen=10)
        self.velocity_samples = deque(maxlen=10)
        self.heading_status, self.heading_status_stamp = 4, 1000.0
        self.heading_cleared_stamp = self.heading_std_stamp = None
        self.heading_std_rad = math.nan
        self.max_heading_std_rad = math.radians(1.0)
        self.heading_invalid_reported = False
        self.last_state_stamp = None
        self.ready = True
        self.gnss_paused = False
        self.last_error_time = 0.0
        for k in ('imu_pub', 'odom_pub', 'odom_init_pub', 'gnss_pub', 'gnss_origin_pub',
                  'heading_invalid_pub'):
            setattr(self, k, Sink())

    def report_preparing(self, reason):
        self.ready = False

    def get_logger(self):
        return SimpleNamespace(info=lambda msg: None, warning=lambda msg, **kwargs: None)


for method in ('on_raw', 'on_recovery_ndt', 'on_recovery_wheel', 'process_state',
               'heading_issue', 'update_heading_gate',
               'reset_motion_window', 'check_gnss', 'reject_gnss', 'report_gnss_wait',
               'publish_position', 'publish_imu', 'publish_odometry', 'publish_gnss'):
    setattr(Probe, method, getattr(Deta100Process, method))
Probe.stamp_from_seconds = staticmethod(Deta100Process.stamp_from_seconds)


def state(roll=0.0, pitch=0.0, heading=math.pi/2):
    # Stationary specific force R_NED_FRD^T * (0, 0, -g).
    return dict(SYSTEM_STATUS=0, FILTER_STATUS=0x63,
                LATITUDE=0.7, LONGITUDE=2.0, HEIGHT=50.0,
                ROLL=roll, PITCH=pitch, HEADING=heading,
                BODY_ACCELERATION_X=9.81*math.sin(pitch),
                BODY_ACCELERATION_Y=-9.81*math.sin(roll)*math.cos(pitch),
                BODY_ACCELERATION_Z=-9.81*math.cos(roll)*math.cos(pitch),
                ANGULAR_VELOCITY_X=1.0, ANGULAR_VELOCITY_Y=2.0,
                ANGULAR_VELOCITY_Z=3.0,
                VELOCITY_NORTH=0.0, VELOCITY_EAST=0.0, VELOCITY_DOWN=0.0)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def rpy(q):
    a = rotation(q)
    return math.atan2(a[2][1], a[2][2]), math.asin(-a[2][0]), math.atan2(a[1][0], a[0][0])


class ImuContractTests(unittest.TestCase):
    def assert_vector(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=10)

    def test_cardinal_headings_and_frame(self):
        for heading, forward in ((0, (0, 1, 0)), (math.pi/2, (1, 0, 0)),
                                 (math.pi, (0, -1, 0)), (3*math.pi/2, (-1, 0, 0))):
            n = Probe()
            n.process_state(state(heading=heading), 1000.0)
            imu = n.imu_pub.last
            self.assertEqual(imu.header.frame_id, 'imu_link')
            a = rotation(imu.orientation)
            self.assert_vector([row[0] for row in a], forward)
            self.assert_vector([row[2] for row in a], (0, 0, 1))

    def test_tilted_orientation_against_independent_basis_change(self):
        for r, p, h in ((.3, -.4, 1.2), (-1.2, .7, -2.4), (.4, 1.5, 3.0)):
            cr, sr, cp, sp, ch, sh = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(h), math.sin(h)
            # Source rotation = Rz(heading) Ry(pitch) Rx(roll), NED <- FRD.
            source = ((ch*cp, ch*sp*sr-sh*cr, ch*sp*cr+sh*sr),
                      (sh*cp, sh*sp*sr+ch*cr, sh*sp*cr-ch*sr),
                      (-sp, cp*sr, cp*cr))
            target = [source[1], source[0], [-v for v in source[2]]]
            target = [[row[0], -row[1], -row[2]] for row in target]
            n = Probe()
            n.process_state(state(r, p, h), 1000.0)
            for actual, expected in zip(rotation(n.imu_pub.last.orientation), target):
                self.assert_vector(actual, expected)

    def test_lego_gravity_residual_level_and_tilted(self):
        for angles in ((0, 0, 0), (.3, -.4, 1.2), (-.5, .6, -2.4)):
            n = Probe()
            n.process_state(state(*angles), 1000.0)
            imu = n.imu_pub.last
            r, p, _ = rpy(imu.orientation)
            a = imu.linear_acceleration
            # Actual featureAssociation.cpp axis permutation and compensation.
            residual = (a.y-math.sin(r)*math.cos(p)*9.81,
                        a.z-math.cos(r)*math.cos(p)*9.81,
                        a.x+math.sin(p)*9.81)
            self.assert_vector(residual, (0, 0, 0))

    def test_gyro_and_odometry_use_flu(self):
        n = Probe()
        n.process_state(state(), 1000.0)
        for v in (n.imu_pub.last.angular_velocity, n.odom_pub.last.twist.twist.angular,
                  n.odom_init_pub.last.twist.twist.angular):
            self.assert_vector((v.x, v.y, v.z), (1, -2, -3))

    def test_angle_wrap_mean_and_variance(self):
        n = Probe()
        for i, degrees in enumerate((179, -179)):
            n.process_state(state(heading=math.pi/2-math.radians(degrees)), 1000+i*.01)
        imu = n.imu_pub.last
        self.assertAlmostEqual(abs(rpy(imu.orientation)[2]), math.pi)
        self.assertAlmostEqual(imu.orientation_covariance[8], 2*math.radians(1)**2)
        self.assertAlmostEqual(abs(imu.angular_velocity_covariance[6]), math.pi)
        self.assertAlmostEqual(abs(imu.angular_velocity_covariance[3]), 180.0)

    def test_legacy_pitch_metadata_includes_calibration(self):
        n = Probe()
        n.pitch_offset = .02
        n.process_state(state(pitch=.1), 1000.0)
        imu = n.imu_pub.last
        pitch = rpy(imu.orientation)[1]
        self.assertAlmostEqual(pitch, -.08)
        self.assertAlmostEqual(imu.angular_velocity_covariance[5], pitch)
        self.assertAlmostEqual(imu.angular_velocity_covariance[2], math.degrees(pitch))

    def test_status_nan_and_other_acceleration_source_do_not_publish(self):
        for change in (dict(SYSTEM_STATUS=1), dict(FILTER_STATUS=3), dict(BODY_ACCELERATION_Z=float('nan'))):
            n = Probe()
            f = state()
            f.update(change)
            n.process_state(f, 1000.0)
            self.assertIsNone(n.imu_pub.last)
        n = Probe()
        n.on_raw(String(data=json.dumps(dict(msg='MSG_BODY_ACCELERATION', ts=1000.0,
                    fields=dict(BODY_ACCELERATION_X=0, BODY_ACCELERATION_Y=0, BODY_ACCELERATION_Z=0)))))
        self.assertIsNone(n.imu_pub.last)
        n.process_state(state(), 1000.0)
        self.assertAlmostEqual(n.imu_pub.last.linear_acceleration.z, 9.81)

    def test_antipodal_window_suppresses_ambiguous_output(self):
        n = Probe()
        for i, yaw in enumerate((0.0, math.pi)):
            n.on_raw(String(data=json.dumps(dict(msg='MSG_SYS_STATE', ts=1000+i*.01,
                        fields=state(heading=math.pi/2-yaw)))))
        self.assertEqual(len(n.imu_pub.messages), 1)


class GnssPositionTests(unittest.TestCase):
    def test_fixed_position_jump_is_rejected_until_consistent_recovery(self):
        n = Probe(confirmation_samples=3)
        normal = state()
        for i in range(3):
            n.process_state(normal, 1000.0 + i * 0.01)
        for i in range(3, 8):
            # A falsely fixed position repeated several times must not replace the anchor.
            n.process_state(dict(normal, LATITUDE=normal['LATITUDE'] + 5.0 / EARTH_RADIUS_M,
                                 LATITUDE_STD_DEV=0.01, LONGITUDE_STD_DEV=0.01),
                            1000.0 + i * 0.01)
        self.assertEqual(len(n.imu_pub.messages), 6)
        for i in (8, 9):
            n.process_state(normal, 1000.0 + i * 0.01)
        for output in (n.gnss_pub, n.odom_pub, n.odom_init_pub):
            self.assertEqual(len(output.messages), 1)
        n.process_state(normal, 1000.1)
        self.assertEqual(len(n.gnss_pub.messages), 2)
        self.assertEqual(len(n.gnss_origin_pub.messages), 1)
        self.assertAlmostEqual(n.odom_pub.last.pose.pose.position.y, 0.0)

    def test_moving_during_float_fix_keeps_imu_and_recovers_at_new_position(self):
        n = Probe(confirmation_samples=3)
        normal = dict(state(), VELOCITY_NORTH=1.0)
        for i in range(9):
            elapsed = i * 0.1
            f = dict(normal, LATITUDE=normal['LATITUDE'] + elapsed / EARTH_RADIUS_M)
            if 3 <= i < 6:
                f.update(FILTER_STATUS=0x53, LATITUDE=float('nan'), HEIGHT=500.0, VELOCITY_NORTH=1.5)
            n.process_state(f, 1000.0 + elapsed)
        self.assertEqual(len(n.imu_pub.messages), 7)
        self.assertEqual(len(n.gnss_pub.messages), 2)
        self.assertAlmostEqual(n.odom_pub.last.pose.pose.position.y, 0.6, places=6)
        self.assertAlmostEqual(n.odom_pub.last.twist.twist.linear.x, 1.0)
        self.assertAlmostEqual(n.imu_pub.last.angular_velocity_covariance[0], 0.0)

    def test_startup_outlier_cannot_set_origin_and_quality_gates_height(self):
        n = Probe(confirmation_samples=3)
        normal = state()
        n.process_state(dict(normal, LATITUDE=normal['LATITUDE'] - 5.0 / EARTH_RADIUS_M), 1000.0)
        for i in (1, 2):
            n.process_state(normal, 1000.0 + i * 0.01)
        self.assertIsNone(n.gnss_origin_pub.last)
        n.process_state(normal, 1000.03)
        self.assertAlmostEqual(n.gnss_origin_pub.last.latitude, math.degrees(normal['LATITUDE']))
        n.process_state(dict(normal, HEIGHT=100.0), 1000.04)
        n.process_state(dict(normal, LATITUDE_STD_DEV=0.4, LONGITUDE_STD_DEV=0.4), 1000.05)
        self.assertEqual(len(n.gnss_pub.messages), 1)
        self.assertEqual(len(n.imu_pub.messages), 3)
        self.assertAlmostEqual(n.imu_pub.last.angular_velocity_covariance[0], 0.0)

    def test_missing_heading_std_signals_planner_and_suspends_localization(self):
        n = Probe()
        n.process_state(state(), 1000.0)
        for stamp, status in ((1000.125, 0), (1000.250, 0), (1000.0, 4)):
            n.on_raw(String(data=json.dumps(dict(msg='MSG_STATUS', ts=stamp,
                                               fields={'FILTER_STATUS': status}))))
        n.process_state(state(), 1000.260)
        self.assertEqual(len(n.imu_pub.messages), 1)
        self.assertEqual(len(n.gnss_pub.messages), 1)
        self.assertEqual(len(n.odom_pub.messages), 1)
        self.assertEqual(len(n.odom_init_pub.messages), 1)
        self.assertEqual(len(n.heading_invalid_pub.messages), 1)
        self.assertEqual((n.heading_invalid_pub.last.sec, n.heading_invalid_pub.last.nanosec),
                         (1000, 250_000_000))

    def test_heading_std_allows_running_output_after_clear_and_rejects_spike(self):
        n = Probe()
        n.process_state(state(), 1000.0)
        n.on_raw(String(data=json.dumps(dict(msg='MSG_EULER_ORIEN_STD_DEV', ts=1000.01,
                                             fields=dict(HEADING_STD_DEV=0.009)))))
        n.on_raw(String(data=json.dumps(dict(msg='MSG_STATUS', ts=1000.02,
                                             fields=dict(FILTER_STATUS=0)))))
        n.process_state(state(), 1000.021)
        self.assertEqual(len(n.odom_pub.messages), 1)
        self.assertIsNone(n.heading_invalid_pub.last)

        for stamp, std in ((1000.025, 1.0), (1000.035, 34.4), (1000.045, 0.7)):
            n.on_raw(String(data=json.dumps(dict(msg='MSG_EULER_ORIEN_STD_DEV', ts=stamp,
                                                 fields=dict(HEADING_STD_DEV=math.radians(std))))))
            n.process_state(state(), stamp + 0.001)
        self.assertEqual(len(n.imu_pub.messages), 3)
        self.assertEqual(len(n.odom_pub.messages), 3)
        self.assertEqual(len(n.heading_invalid_pub.messages), 1)
        self.assertEqual(n.heading_invalid_pub.last.nanosec, 35_000_000)

        n.process_state(state(), 1000.246)
        self.assertEqual(len(n.odom_pub.messages), 3)
        self.assertEqual(len(n.heading_invalid_pub.messages), 2)

    def test_heading_relaxation_keeps_strict_startup_and_can_be_disabled(self):
        for startup in (True, False):
            n = Probe()
            if not startup:
                n.process_state(state(), 1000.0)
                n.max_heading_std_rad = 0.0
            n.on_raw(String(data=json.dumps(dict(msg='MSG_STATUS', ts=1000.02,
                                                 fields=dict(FILTER_STATUS=0)))))
            n.on_raw(String(data=json.dumps(dict(msg='MSG_EULER_ORIEN_STD_DEV', ts=1000.025,
                                                 fields=dict(HEADING_STD_DEV=0.012)))))
            n.process_state(state(), 1000.03)
            self.assertEqual(len(n.odom_pub.messages), 0 if startup else 1)
            self.assertEqual(len(n.heading_invalid_pub.messages), 1)

    def test_heading_requires_fresh_status_after_raw_gap_without_false_loss_event(self):
        n = Probe()
        normal = state()
        n.process_state(normal, 1000.0)
        for name, stamp, fields in (
                ('MSG_STATUS', 1000.02, dict(FILTER_STATUS=0)),
                ('MSG_EULER_ORIEN_STD_DEV', 1000.025, dict(HEADING_STD_DEV=0.012)),
                ('MSG_SYS_STATE', 1000.03, normal),
                ('MSG_SYS_STATE', 1002.00, normal),
                ('MSG_STATUS', 1002.01, dict(FILTER_STATUS=0)),
                ('MSG_SYS_STATE', 1002.015, normal),
                ('MSG_EULER_ORIEN_STD_DEV', 1002.02, dict(HEADING_STD_DEV=0.012)),
                ('MSG_SYS_STATE', 1002.025, normal)):
            n.on_raw(String(data=json.dumps(dict(msg=name, ts=stamp, fields=fields))))
        self.assertEqual([m.header.stamp.sec for m in n.odom_pub.messages], [1000, 1000, 1002])
        self.assertIsNone(n.heading_invalid_pub.last)

    def test_duplicate_and_old_frames_do_not_count_toward_recovery(self):
        n = Probe(confirmation_samples=3)
        for stamp in (1000.0, 1000.01, 1000.01, 1000.005):
            n.process_state(state(), stamp)
        self.assertIsNone(n.gnss_origin_pub.last)
        n.process_state(state(), 1000.02)
        self.assertIsNotNone(n.gnss_origin_pub.last)

    def test_short_input_gap_allows_real_motion_but_requires_confirmation(self):
        n = Probe(confirmation_samples=3)
        normal = state()
        for stamp in (1000.0, 1000.01, 1000.02):
            n.process_state(normal, stamp)
        moved = dict(normal, LATITUDE=normal['LATITUDE'] + 0.7 / EARTH_RADIUS_M)
        for stamp in (1000.9, 1000.91):
            n.process_state(moved, stamp)
        self.assertEqual(len(n.odom_pub.messages), 1)
        n.process_state(moved, 1000.92)
        self.assertAlmostEqual(n.odom_pub.last.pose.pose.position.y, 0.7, places=6)

    def gap_after_moving(self, ndt_jump=False, wheel_missing=False):
        n = Probe(confirmation_samples=3)
        n.gap_recovery = GnssGapRecovery(3)
        for i in range(-2, 33):
            elapsed = i * 0.05
            stamp = 1000.02 + elapsed
            x = 2.0 * min(elapsed, 1.0)
            if ndt_jump and elapsed >= 0.60:
                x += 3.0
            n.gap_recovery.add_ndt(stamp, (x, 0.0, 0.0, 0.0))
            if not wheel_missing or not 0.25 < elapsed < 0.75:
                n.gap_recovery.add_wheel(stamp, 2.0 if elapsed < 1.0 else 0.0, 0.0)
        normal = state()
        for stamp in (1000.0, 1000.01, 1000.02):
            n.process_state(normal, stamp)
        n.heading_status_stamp = 1001.60
        return n, normal

    def test_recovery_requires_three_positions_consistent_with_ndt_and_wheel_motion(self):
        n, normal = self.gap_after_moving()
        origin = n.gnss_origin_pub.last
        moved = dict(normal, LONGITUDE=normal['LONGITUDE'] +
                     2.0 / (EARTH_RADIUS_M * math.cos(normal['LATITUDE'])))
        for stamp in (1001.63, 1001.64, 1001.64, 1001.635):
            n.process_state(moved, stamp)
        self.assertEqual(len(n.odom_pub.messages), 1)
        n.process_state(moved, 1001.65)
        self.assertAlmostEqual(n.odom_pub.last.pose.pose.position.x, 2.0, places=6)
        self.assertEqual(len(n.odom_init_pub.messages), 2)
        self.assertEqual(len(n.gnss_pub.messages), 2)
        self.assertIs(n.gnss_origin_pub.last, origin)
        self.assertEqual(len(n.gnss_origin_pub.messages), 1)
        n.process_state(moved, 1001.66)
        self.assertEqual(len(n.odom_pub.messages), 3)

    def test_gap_does_not_validate_jumps_or_motion_without_independent_evidence(self):
        for description, shift, angle, height, options in (
            ('GNSS jump', 5.0, 0.0, 0.0, {}),
            ('wrong direction', 2.0, math.pi / 2.0, 0.0, {}),
            ('height jump', 2.0, 0.0, 3.0, {}),
            ('NDT jump', 2.0, 0.0, 0.0, {'ndt_jump': True}),
            ('wheel gap', 2.0, 0.0, 0.0, {'wheel_missing': True}),
        ):
            with self.subTest(description=description):
                n, normal = self.gap_after_moving(**options)
                moved = dict(normal,
                             LATITUDE=normal['LATITUDE'] + shift * math.sin(angle) / EARTH_RADIUS_M,
                             LONGITUDE=normal['LONGITUDE'] + shift * math.cos(angle) /
                             (EARTH_RADIUS_M * math.cos(normal['LATITUDE'])),
                             HEIGHT=normal['HEIGHT'] + height)
                for stamp in (1001.63, 1001.64, 1001.65, 1001.66, 1001.67):
                    n.process_state(moved, stamp)
                self.assertEqual(len(n.odom_pub.messages), 1)
                self.assertGreater(len(n.imu_pub.messages), 1)


if __name__ == '__main__':
    unittest.main()
