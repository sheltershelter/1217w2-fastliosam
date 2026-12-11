#!/usr/bin/python3
"""No hardware access: protocol examples, steady-time state machine, worker faults."""
import math
import queue
import struct
import threading
import time
import unittest
from unittest.mock import patch

from scout_mini_base.driver import CAN_FRAME, Driver, SocketCan
from scout_mini_base.protocol import FEEDBACK_ID, MODE_ID, MOTION_ID, STATUS_ID, ZERO, Watchdog


def status(mode=1, state=0, fault=0):
    return bytes((state, mode, 0, 240, 0, fault, 0, 1))


def command(v=0.15, w=0.0):
    return (v, 0.0, 0.0, 0.0, 0.0, w)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.gate = Watchdog()
        self.gate.receive_status(status(), 1.0)
        self.gate.set_brake(False, 1.0)
        self.gate.set_command(command(), 1.0)

    def test_manual_examples_and_negative_encoding(self):
        self.assertEqual(self.gate.decide(1.01).payload(), bytes.fromhex('0096000000000000'))
        self.gate.set_command(command(0, 0.2), 1.01)
        self.assertEqual(self.gate.decide(1.01).payload(), bytes.fromhex('000000c800000000'))
        self.gate.set_command(command(-0.15, -0.2), 1.02)
        self.assertEqual(self.gate.decide(1.02).payload(), bytes.fromhex('ff6aff3800000000'))

    def test_common_scaling_and_hard_limits(self):
        for v, w in ((12.5, 2.1), (-12.5, -2.1), (0.6, 2.1), (1.5, 1.0)):
            self.gate.set_command(command(v, w), 1.01)
            d = self.gate.decide(1.01)
            self.assertLessEqual(abs(d.linear), 1.5)
            self.assertLessEqual(abs(d.angular), 1)
            self.assertAlmostEqual(d.linear / d.angular, v / w)
            self.assertEqual(d.payload()[4:], bytes(4))

    def test_invalid_components_stop(self):
        for i in range(6):
            values = list(command())
            values[i] = math.nan
            self.gate.set_command(values, 1.02)
            self.assertEqual(self.gate.decide(1.02).reason, 'INVALID_COMMAND')
            self.assertEqual(self.gate.decide(1.02).payload(), ZERO)
        for i in (1, 2, 3, 4):
            values = list(command())
            values[i] = 0.1
            self.gate.set_command(values, 1.02)
            self.assertEqual(self.gate.decide(1.02).payload(), ZERO)

    def test_field_trial_speed_limit(self):
        gate = Watchdog(linear_limit=2.0)
        gate.receive_status(status(), 1.0)
        gate.set_brake(False, 1.0)
        gate.set_command(command(2.0), 1.0)
        decision = gate.decide(1.01)
        self.assertEqual(decision.reason, 'ACTIVE')
        self.assertEqual(decision.payload(), bytes.fromhex('07d0000000000000'))
        gate.set_command(command(2.1), 1.02)
        decision = gate.decide(1.02)
        self.assertEqual(decision.reason, 'ACTIVE_LIMITED')
        self.assertAlmostEqual(decision.linear, 2.0)

    def test_startup_and_mode_change_require_fresh_inputs(self):
        gate = Watchdog()
        gate.set_brake(False, 0)
        gate.set_command(command(), 0)
        self.assertEqual(gate.decide(0).payload(), ZERO)
        gate.receive_status(status(), 0.1)
        self.assertEqual(gate.decide(0.1).reason, 'WAITING_INPUTS')
        gate.set_brake(False, 0.1)
        gate.set_command(command(), 0.1)
        self.assertEqual(gate.decide(0.11).reason, 'ACTIVE')
        gate.receive_status(status(mode=3), 0.12)
        self.assertFalse(gate.should_enable(0.12))
        self.assertEqual(gate.decide(0.12).payload(), ZERO)
        gate.receive_status(status(), 0.13)
        self.assertEqual(gate.decide(0.13).reason, 'WAITING_INPUTS')

    def test_mode_enable_only_normal_fresh_standby(self):
        for mode, state, fault, expected in ((0, 0, 0, True), (0, 0, 2, True),
                                             (0, 2, 0, False), (0, 0, 4, False),
                                             (3, 0, 0, False), (1, 0, 0, False)):
            self.gate.receive_status(status(mode, state, fault), 1.02)
            self.assertEqual(self.gate.should_enable(1.03), expected)
            self.assertFalse(self.gate.should_enable(2.0))

    def test_fault_bits_and_warning(self):
        self.gate.receive_status(status(fault=2), 1.01)
        self.assertEqual(self.gate.decide(1.02).reason, 'ACTIVE')
        self.assertEqual(self.gate.status[2], 24.0)
        for fault in (1, 4, 8, 16, 32, 64, 128):
            self.gate.receive_status(status(fault=fault), 1.02)
            self.assertEqual(self.gate.decide(1.02).reason, 'VEHICLE_FAULT')
            self.assertEqual(self.gate.decide(1.02).payload(), ZERO)

    def test_status_timeout_and_malformed_status(self):
        self.assertEqual(self.gate.decide(1.31).reason, 'STATUS_TIMEOUT')
        self.gate.receive_status(status(), 1.32)
        self.assertEqual(self.gate.decide(1.32).reason, 'WAITING_INPUTS')
        self.gate.receive_status(b'\x00', 1.33)
        self.assertEqual(self.gate.decide(1.33).reason, 'WAITING_STATUS')

    def test_default_status_margin_survives_200ms_jitter(self):
        # Keep both ROS inputs fresh while normal status arrives at 200 ms
        # with small transport/scheduling delays. Feedback must not erase them.
        now = 1.0
        for gap in (0.202, 0.218, 0.200, 0.240) * 3:
            now += gap
            self.gate.set_brake(False, now - 0.01)
            self.gate.set_command(command(), now - 0.01)
            self.gate.receive_status(status(), now)
            self.assertEqual(self.gate.decide(now).reason, 'ACTIVE')

    def test_real_status_timeout_stops_and_requires_fresh_inputs(self):
        # Loss of feedback must stop even when command/release are still fresh.
        self.gate.set_brake(False, 1.29)
        self.gate.set_command(command(), 1.29)
        self.assertEqual(self.gate.decide(1.301).reason, 'STATUS_TIMEOUT')
        self.assertEqual(self.gate.decide(1.301).payload(), ZERO)
        self.gate.receive_status(status(), 1.32)
        self.assertEqual(self.gate.decide(1.32).reason, 'WAITING_INPUTS')
        self.gate.set_brake(False, 1.33)
        self.assertEqual(self.gate.decide(1.33).payload(), ZERO)
        self.gate.set_command(command(), 1.34)
        self.assertEqual(self.gate.decide(1.34).reason, 'ACTIVE')

    def test_status_interval_and_reset_cause_are_retained(self):
        self.gate.receive_status(status(), 1.20)
        self.assertAlmostEqual(self.gate.status_interval_sec, 0.20)
        self.assertAlmostEqual(self.gate.max_status_interval_sec, 0.20)
        self.gate.receive_status(status(), 1.51)
        self.assertEqual(self.gate.last_input_reset_reason, 'STATUS_TIMEOUT')
        self.assertAlmostEqual(self.gate.status_interval_sec, 0.31)
        self.gate.receive_status(status(), 1.71)
        self.assertAlmostEqual(self.gate.status_interval_sec, 0.20)
        self.assertAlmostEqual(self.gate.max_status_interval_sec, 0.31)
        self.gate.reset_transport()
        self.assertIsNone(self.gate.status_interval_sec)
        self.assertIsNone(self.gate.max_status_interval_sec)
        self.assertEqual(self.gate.last_input_reset_reason, 'TRANSPORT_RESET')

    def test_command_and_brake_individual_timeouts(self):
        self.gate.receive_status(status(), 1.15)
        self.gate.set_brake(False, 1.20)
        self.assertEqual(self.gate.decide(1.26).reason, 'COMMAND_TIMEOUT')
        self.assertEqual(self.gate.decide(1.265).reason, 'COMMAND_TIMEOUT')
        self.gate.set_command(command(), 1.27)
        self.assertEqual(self.gate.decide(1.27).reason, 'COMMAND_TIMEOUT')
        self.gate.set_brake(False, 1.27)
        self.assertEqual(self.gate.decide(1.27).reason, 'ACTIVE')
        self.gate.receive_status(status(), 1.30)
        self.gate.receive_status(status(), 1.40)
        self.gate.set_command(command(), 1.50)
        self.assertEqual(self.gate.decide(1.53).reason, 'BRAKE_TIMEOUT')

    def test_parking_release_does_not_replay_old_command(self):
        self.gate.set_brake(True, 1.01)
        self.assertEqual(self.gate.decide(1.01).reason, 'PARKED')
        self.gate.set_command(command(), 1.02)
        self.gate.set_brake(False, 1.03)
        self.assertEqual(self.gate.decide(1.03).reason, 'WAITING_INPUTS')
        self.gate.set_command(command(), 1.04)
        self.assertEqual(self.gate.decide(1.04).reason, 'ACTIVE')

    def test_invalid_parameter_limits(self):
        for kw in ({'command_timeout': 0}, {'status_timeout': 0.5},
                   {'command_timeout': 0.01}, {'linear_limit': 2.01},
                   {'angular_limit': 1.01}, {'linear_limit': float('nan')}):
            with self.assertRaises(ValueError):
                Watchdog(**kw)


class FakeTransport:
    def __init__(self):
        self.incoming = queue.Queue()
        self.outgoing = []
        self.lock = threading.Lock()
        self.fail_send = False
        self.closed = False

    def receive(self):
        try:
            return self.incoming.get_nowait()
        except queue.Empty:
            return None

    def send(self, can_id, data):
        if self.fail_send:
            raise OSError('injected CAN bus failure')
        with self.lock:
            self.outgoing.append((time.monotonic(), can_id, data))

    def close(self):
        self.closed = True

    def frames(self):
        with self.lock:
            return list(self.outgoing)


def until(predicate, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError('timed out waiting for condition')


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.can = FakeTransport()
        self.driver = Driver(Watchdog(command_timeout=0.10, status_timeout=0.10), lambda: self.can)
        self.driver.start()
        self.addCleanup(self.driver.close)
        until(lambda: self.driver.snapshot()[0]['connected'])

    def feed(self, commands=True, brake=True, duration=0.15, mode=1):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.can.incoming.put((STATUS_ID, status(mode=mode)))
            if brake:
                self.driver.brake(False)
            if commands:
                self.driver.command(command())
            time.sleep(0.01)

    def last_motion(self):
        return [f for f in self.can.frames() if f[1] == MOTION_ID][-1]

    def test_worker_stops_without_ros_callbacks_or_ros_clock(self):
        self.feed()
        self.assertNotEqual(self.last_motion()[2], ZERO)
        cutoff = time.monotonic()
        # Keep chassis feedback alive, stop both upstream callbacks.
        self.feed(commands=False, brake=False, duration=0.20)
        frames = [f for f in self.can.frames() if f[1] == MOTION_ID and f[0] > cutoff + 0.12]
        self.assertGreaterEqual(len(frames), 3)
        self.assertTrue(all(f[2] == ZERO for f in frames))
        self.feed()
        self.assertNotEqual(self.last_motion()[2], ZERO)

    def test_only_one_input_stream_cannot_hold_motion(self):
        for commands, brake in ((False, True), (True, False)):
            self.feed()
            self.assertNotEqual(self.last_motion()[2], ZERO)
            self.feed(commands=commands, brake=brake, duration=0.20)
            self.assertEqual(self.last_motion()[2], ZERO)

    def test_status_loss_ignores_live_commands_and_feedback_decodes(self):
        self.feed()
        self.can.incoming.put((FEEDBACK_ID, struct.pack('>hhh2x', -150, 200, 0)))
        until(lambda: self.driver.snapshot()[1] == (-0.15, 0.2, 0.0))
        end = time.monotonic() + 0.18
        while time.monotonic() < end:
            self.driver.brake(False)
            self.driver.command(command())
            time.sleep(0.01)
        self.assertEqual(self.last_motion()[2], ZERO)
        self.assertEqual(self.driver.snapshot()[0]['state'], 'STATUS_TIMEOUT')

    def test_bus_failure_reconnect_requires_new_commands(self):
        self.feed()
        self.can.fail_send = True
        until(lambda: self.driver.snapshot()[0]['state'] == 'CAN_ERROR')
        self.assertTrue(self.can.closed)
        self.assertIsNone(self.driver.watchdog.command)
        # Supply a new transport after the failed connection.
        replacement = FakeTransport()
        self.driver.transport_factory = lambda: replacement
        until(lambda: self.driver.snapshot()[0]['connected'])
        replacement.incoming.put((STATUS_ID, status()))
        until(lambda: self.driver.snapshot()[0]['state'] == 'WAITING_INPUTS')
        self.assertTrue(all(f[2] == ZERO for f in replacement.frames() if f[1] == MOTION_ID))

    def test_mode_enable_and_shutdown_zero_frames(self):
        self.feed(commands=False, brake=False, mode=0)
        modes = [f for f in self.can.frames() if f[1] == MODE_ID]
        self.assertEqual(len(modes), 1)
        self.assertEqual(modes[0][2], b'\x01')
        self.feed()
        self.driver.close()
        self.assertTrue(self.can.closed)
        self.assertTrue(all(f[2] == ZERO for f in self.can.frames()[-3:]))
        self.assertIsNone(self.driver.fatal_error)


class SocketTests(unittest.TestCase):
    @patch('scout_mini_base.driver.socket.socket')
    def test_linux_wire_layout_filters_and_errors(self, constructor):
        sock = constructor.return_value
        can = SocketCan('test-can')
        sock.bind.assert_called_once_with(('test-can',))
        sock.send.return_value = 16
        can.send(MOTION_ID, ZERO)
        self.assertEqual(sock.send.call_args.args[0], bytes.fromhex('11010000080000000000000000000000'))
        sock.recv.return_value = CAN_FRAME.pack(STATUS_ID, 8, status())
        self.assertEqual(can.receive(), (STATUS_ID, status()))
        for flag in (0x80000000, 0x40000000):
            sock.recv.return_value = CAN_FRAME.pack(STATUS_ID | flag, 8, status())
            self.assertEqual(can.receive(), (-1, b''))
        sock.recv.return_value = CAN_FRAME.pack(0x20000040, 8, ZERO)
        with self.assertRaises(OSError):
            can.receive()
        sock.send.side_effect = BlockingIOError('queue full')
        with self.assertRaises(OSError):
            can.send(MOTION_ID, ZERO)
        can.close()
        sock.close.assert_called_once()


if __name__ == '__main__':
    unittest.main(verbosity=2)
