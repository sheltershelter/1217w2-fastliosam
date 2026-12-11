"""Bounded CANNet/SocketCAN I/O and a watchdog independent of ROS spinning."""

import errno
import select
import socket
import struct
import threading
import time

from .protocol import FEEDBACK_ID, MODE_ID, MOTION_ID, PERIOD, STATUS_ID, ZERO, Decision

CAN_FRAME = struct.Struct('=IB3x8s')
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000


class SocketCan:
    def __init__(self, interface):
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            mask = 0x7FF | CAN_EFF_FLAG | CAN_RTR_FLAG
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                 b''.join(struct.pack('=II', i, mask)
                                          for i in (STATUS_ID, FEEDBACK_ID)))
            # Linux CAN_RAW_ERR_FILTER=2: TX timeout, controller error, bus-off.
            self.sock.setsockopt(socket.SOL_CAN_RAW, 2, struct.pack('=I', 0x01 | 0x04 | 0x40))
            self.sock.setblocking(False)
            self.sock.bind((interface,))
        except BaseException:
            self.sock.close()
            raise

    def receive(self):
        try:
            packet = self.sock.recv(CAN_FRAME.size)
        except BlockingIOError:
            return None
        if len(packet) != CAN_FRAME.size:
            raise OSError('short SocketCAN frame')
        can_id, dlc, data = CAN_FRAME.unpack(packet)
        if can_id & CAN_ERR_FLAG:
            raise OSError(f'CAN error frame: 0x{can_id:x}')
        if can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG) or dlc > 8:
            return (-1, b'')
        return can_id, data[:dlc]

    def send(self, can_id, data):
        if self.sock.send(CAN_FRAME.pack(can_id, len(data), data)) != CAN_FRAME.size:
            raise OSError('short SocketCAN write')

    def close(self):
        self.sock.close()


class GcanTcp:
    """GCAN-212 TCP: info byte, big-endian 32-bit ID, eight padded data bytes.

    No application TX queue: a blocked/partial write poisons this connection.
    Never append another frame (including a zero) to an incomplete TCP frame.
    """

    def __init__(self, host, port):
        self.buffer = bytearray()
        self.failed = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self.sock.setblocking(False)
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1024)
            # Bound outstanding unacknowledged data on Linux. This cannot
            # guarantee the gateway/vehicle's execution latency after receipt.
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, 100)
            error = self.sock.connect_ex((host, port))
            if error not in (0, errno.EINPROGRESS, errno.EWOULDBLOCK, errno.EALREADY):
                raise OSError(error, 'CANNet TCP connect failed')
            if error:
                _, writable, _ = select.select([], [self.sock], [], 0.05)
                if not writable:
                    raise TimeoutError('CANNet TCP connect exceeded 50 ms')
                error = self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                if error:
                    raise OSError(error, 'CANNet TCP connect failed')
        except BaseException:
            self.sock.close()
            raise

    def receive(self):
        if len(self.buffer) < 13:
            try:
                chunk = self.sock.recv(13 * 64)
            except BlockingIOError:
                return None
            if not chunk:
                raise ConnectionError('CANNet TCP peer closed')
            self.buffer.extend(chunk)
        if len(self.buffer) < 13:
            return None
        packet = bytes(self.buffer[:13])
        del self.buffer[:13]
        info = packet[0]
        dlc = info & 0x0F
        can_id = int.from_bytes(packet[1:5], 'big')
        # Includes heartbeat AA..., remote, extended and UDP/config records.
        if info & 0xF0 or dlc > 8 or can_id > 0x7FF:
            return (-1, b'')
        return can_id, packet[5:5 + dlc]

    def send(self, can_id, data):
        if self.failed:
            raise OSError('CANNet TCP stream invalidated; reconnect required')
        if not 0 <= can_id <= 0x7FF or len(data) > 8:
            raise ValueError('CANNet requires a standard CAN frame with DLC <= 8')
        packet = bytes([len(data)]) + can_id.to_bytes(4, 'big') + data.ljust(8, b'\0')
        try:
            if self.sock.send(packet) != 13:
                raise OSError('partial CANNet TCP write')
        except OSError:
            self.failed = True
            raise

    def close(self):
        self.sock.close()


class Driver:
    """Only this thread owns the transport. ROS callbacks share a short lock."""

    def __init__(self, watchdog, transport_factory, enable_can_mode=True):
        self.watchdog = watchdog
        self.transport_factory = transport_factory
        self.enable_can_mode = enable_can_mode
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name='scout-can-watchdog')
        self.fatal_error = None
        self.last_error = ''
        self.decision = Decision('CONNECTING')
        self.connected = False
        self.last_sent_at = None
        self.feedback = None
        self.feedback_at = None

    def start(self):
        self.thread.start()

    def command(self, components):
        with self.lock:
            self.watchdog.set_command(components, time.monotonic())

    def brake(self, value):
        with self.lock:
            self.watchdog.set_brake(value, time.monotonic())

    def snapshot(self):
        with self.lock:
            status = self.watchdog.status
            now = time.monotonic()
            return {
                'state': self.decision.reason, 'connected': self.connected,
                'linear_sent': self.decision.linear, 'angular_sent': self.decision.angular,
                'limited': self.decision.limited, 'last_error': self.last_error,
                'vehicle_state': status[0] if status else None,
                'control_mode': status[1] if status else None,
                'battery_voltage': status[2] if status else None,
                'fault_code': status[3] if status else None,
                'status_age_sec': (now - self.watchdog.status_at
                                   if self.watchdog.status_at is not None else None),
                'status_timeout_sec': self.watchdog.status_timeout,
                'status_interval_sec': self.watchdog.status_interval_sec,
                'max_status_interval_sec': self.watchdog.max_status_interval_sec,
                'command_age_sec': (now - self.watchdog.command_at
                                    if self.watchdog.command_at is not None else None),
                'brake_age_sec': (now - self.watchdog.brake_at
                                  if self.watchdog.brake_at is not None else None),
                'last_input_reset_reason': self.watchdog.last_input_reset_reason,
            }, self.feedback, self.feedback_at

    def close(self):
        self.stop_event.set()
        if self.thread.ident is not None:
            self.thread.join()

    def _disconnect(self, transport, error):
        # Best effort zero before closing; bus failure may make delivery impossible.
        if transport is not None:
            try:
                transport.send(MOTION_ID, ZERO)
            except OSError:
                pass
            transport.close()
        with self.lock:
            self.watchdog.reset_transport()
            self.connected = False
            self.feedback = self.feedback_at = None
            self.decision = Decision('CAN_ERROR')
            self.last_error = str(error)

    def _run(self):
        transport = None
        next_tick = time.monotonic()
        next_connect = next_enable = 0.0
        last_tick = None
        try:
            while not self.stop_event.is_set():
                now = time.monotonic()
                if transport is None and now >= next_connect:
                    try:
                        transport = self.transport_factory()
                        with self.lock:
                            self.watchdog.reset_transport()
                            self.connected = True
                            self.last_error = ''
                        next_enable = 0.0
                    except OSError as error:
                        self._disconnect(None, error)
                        next_connect = now + 0.5
                if transport is not None:
                    try:
                        # Bound work per cycle even if the bus is flooded.
                        for _ in range(64):
                            frame = transport.receive()
                            if frame is None:
                                break
                            can_id, data = frame
                            with self.lock:
                                if can_id == STATUS_ID:
                                    self.watchdog.receive_status(data, time.monotonic())
                                elif can_id == FEEDBACK_ID and len(data) == 8:
                                    v, w, lateral = struct.unpack('>hhh', data[:6])
                                    self.feedback = (v / 1000, w / 1000, lateral / 1000)
                                    self.feedback_at = time.monotonic()
                        with self.lock:
                            now = time.monotonic()
                            # A paused worker must not replay its cached motion on resumption.
                            if last_tick is not None and now - last_tick >= self.watchdog.command_timeout:
                                self.watchdog.invalidate_inputs(cause='WORKER_DELAY')
                            self.decision = self.watchdog.decide(now)
                            transport.send(MOTION_ID, self.decision.payload())
                            self.last_sent_at = now
                            if (self.enable_can_mode and now >= next_enable
                                    and self.watchdog.should_enable(now)):
                                transport.send(MODE_ID, b'\x01')
                                next_enable = now + 1.0
                            last_tick = now
                    except OSError as error:
                        self._disconnect(transport, error)
                        transport = None
                        next_connect = time.monotonic() + 0.5
                next_tick += PERIOD
                now = time.monotonic()
                if next_tick <= now:
                    next_tick = now + PERIOD  # Never burst queued motion frames to catch up.
                self.stop_event.wait(max(0.0, next_tick - now))
        except BaseException as error:
            self.fatal_error = error
            with self.lock:
                self.decision = Decision('WORKER_FAILED')
        finally:
            if transport is not None:
                for _ in range(3):
                    try:
                        transport.send(MOTION_ID, ZERO)
                    except OSError:
                        break
                    time.sleep(PERIOD)
                transport.close()
            with self.lock:
                self.connected = False
                self.watchdog.reset_transport()
                self.decision = Decision('STOPPED')
