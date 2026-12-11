"""GCAN wire/buffering/backpressure tests; mocked sockets, no hardware access."""
import errno
import unittest
from unittest.mock import patch

from scout_mini_base.driver import GcanTcp
from scout_mini_base.protocol import MODE_ID, MOTION_ID, STATUS_ID, ZERO


class GcanTests(unittest.TestCase):
    def setUp(self):
        self.patcher = patch('scout_mini_base.driver.socket.socket')
        self.constructor = self.patcher.start()
        self.addCleanup(self.patcher.stop)
        self.sock = self.constructor.return_value
        self.sock.connect_ex.return_value = 0
        self.sock.send.return_value = 13
        self.can = GcanTcp('127.0.0.1', 4002)

    def test_wire_layout_zero_signed_motion_and_short_mode(self):
        for ident, payload, expected in [
            (MOTION_ID, ZERO, '08000001110000000000000000'),
            (MOTION_ID, bytes.fromhex('ff6aff3800000000'), '0800000111ff6aff3800000000'),
            (MODE_ID, b'\x01', '01000004210100000000000000'),
        ]:
            self.can.send(ident, payload)
            self.assertEqual(self.sock.send.call_args.args[0], bytes.fromhex(expected))
        self.sock.connect_ex.assert_called_once_with(('127.0.0.1', 4002))

    def test_fragmented_and_coalesced_frames(self):
        first = bytes.fromhex('0800000211000100f000000001')
        second = bytes.fromhex('0800000221ff6a00c800000000')
        self.sock.recv.side_effect = [first[:3], first[3:9], first[9:] + second]
        self.assertIsNone(self.can.receive())
        self.assertIsNone(self.can.receive())
        self.assertEqual(self.can.receive(), (STATUS_ID, first[5:]))
        self.assertEqual(self.can.receive(), (0x221, second[5:]))
        self.assertEqual(self.sock.recv.call_count, 3)

    def test_non_data_records_do_not_become_chassis_status(self):
        for header in (0xAA, 0x88, 0x48, 0x28, 0x18, 0x09):
            self.sock.recv.return_value = bytes([header]) + bytes.fromhex('00000211') + ZERO
            self.assertEqual(self.can.receive(), (-1, b''))
        self.sock.recv.return_value = bytes.fromhex('0800000811') + ZERO
        self.assertEqual(self.can.receive(), (-1, b''))

    def test_peer_close_and_would_block(self):
        self.sock.recv.side_effect = BlockingIOError()
        self.assertIsNone(self.can.receive())
        self.sock.recv.side_effect = None
        self.sock.recv.return_value = b''
        with self.assertRaises(ConnectionError):
            self.can.receive()

    def test_partial_write_cannot_be_followed_by_zero_or_replayed(self):
        self.sock.send.return_value = 5
        with self.assertRaises(OSError):
            self.can.send(MOTION_ID, ZERO)
        with self.assertRaises(OSError):
            self.can.send(MOTION_ID, ZERO)
        self.assertEqual(self.sock.send.call_count, 1)

    def test_full_queue_invalidates_connection(self):
        self.sock.send.side_effect = BlockingIOError()
        with self.assertRaises(OSError):
            self.can.send(MOTION_ID, ZERO)
        self.sock.send.side_effect = None
        with self.assertRaises(OSError):
            self.can.send(MOTION_ID, ZERO)
        self.assertEqual(self.sock.send.call_count, 1)

    def test_connect_deadline_and_error_cleanup(self):
        self.sock.connect_ex.return_value = errno.EINPROGRESS
        with patch('scout_mini_base.driver.select.select', return_value=([], [], [])) as wait:
            with self.assertRaises(TimeoutError):
                GcanTcp('127.0.0.1', 4002)
            self.assertEqual(wait.call_args.args[-1], 0.05)
        self.sock.close.assert_called_once()
        self.sock.close.reset_mock()
        self.sock.connect_ex.return_value = errno.ECONNREFUSED
        with self.assertRaises(OSError):
            GcanTcp('127.0.0.1', 4002)
        self.sock.close.assert_called_once()


if __name__ == '__main__':
    unittest.main(verbosity=2)
