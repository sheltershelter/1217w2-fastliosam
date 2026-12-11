"""SCOUT MINI manual tables 3.1--3.5 (500 kbit/s, Motorola).

https://agilexsupport.yuque.com/staff-hso6mo/rg519a/dspq78vav7239xgq
This is NOT the legacy XUV25B protocol, despite some shared CAN IDs.
"""

import math
import struct
from dataclasses import dataclass

MOTION_ID = 0x111
STATUS_ID = 0x211
FEEDBACK_ID = 0x221
MODE_ID = 0x421
PERIOD = 0.020
# The 0x211 status period can be 200 ms; retain 100 ms for transport/scheduling jitter.
DEFAULT_STATUS_TIMEOUT = 0.30
ZERO = bytes(8)


@dataclass(frozen=True)
class Decision:
    reason: str
    linear: float = 0.0
    angular: float = 0.0
    limited: bool = False

    def payload(self):
        return struct.pack('>hh4x', round(self.linear * 1000), round(self.angular * 1000))


class Watchdog:
    """Pure state machine. Caller serializes access; all times are monotonic."""

    def __init__(self, command_timeout=0.25, status_timeout=DEFAULT_STATUS_TIMEOUT,
                 linear_limit=1.5, angular_limit=1.0):
        for name, value, maximum in (
                ('command_timeout', command_timeout, 0.40),
                ('status_timeout', status_timeout, 0.40),
                ('linear_limit', linear_limit, 2.0),
                ('angular_limit', angular_limit, 1.0)):
            if not math.isfinite(value) or not 0 < value <= maximum:
                raise ValueError(f'{name} must be finite and in (0, {maximum}]')
        if min(command_timeout, status_timeout) < 2 * PERIOD:
            raise ValueError('timeouts must be at least 0.04 seconds')
        self.command_timeout = command_timeout
        self.status_timeout = status_timeout
        self.linear_limit = linear_limit
        self.angular_limit = angular_limit
        self.reset_transport()

    def invalidate_inputs(self, reason='WAITING_INPUTS', *, cause=None):
        self.command = None
        self.command_at = None
        self.brake = None
        self.brake_at = None
        self.invalid_command = False
        self.waiting_reason = reason
        self.last_input_reset_reason = cause or reason

    def reset_transport(self):
        self.status = None
        self.status_at = None
        self.status_interval_sec = None
        self.max_status_interval_sec = None
        self.invalidate_inputs(cause='TRANSPORT_RESET')

    def vehicle_reason(self, now):
        if self.status_at is None:
            return 'WAITING_STATUS'
        if not 0 <= now - self.status_at < self.status_timeout:
            return 'STATUS_TIMEOUT'
        state, mode, _, fault = self.status
        if state != 0:
            return 'VEHICLE_ABNORMAL'
        # Bit 1 is only an undervoltage warning; all other set bits inhibit motion.
        if fault & 0xFD:
            return 'VEHICLE_FAULT'
        if mode != 1:
            return 'STANDBY' if mode == 0 else 'REMOTE_OR_UNKNOWN_MODE'
        return ''

    def receive_status(self, data, now):
        previous_reason = self.vehicle_reason(now)
        if len(data) != 8:
            self.reset_transport()
            return
        interval = now - self.status_at if self.status_at is not None else None
        self.status_interval_sec = interval if interval is not None and interval >= 0 else None
        if self.status_interval_sec is not None:
            self.max_status_interval_sec = max(self.max_status_interval_sec or 0.0, interval)
        self.status = (data[0], data[1], int.from_bytes(data[2:4], 'big') / 10, data[5])
        self.status_at = now
        current_reason = self.vehicle_reason(now)
        if previous_reason or current_reason:
            # Keep requiring new inputs after a real timeout, fault or mode change.
            self.invalidate_inputs(cause=current_reason or previous_reason)

    def set_command(self, components, now):
        if (len(components) != 6 or not all(math.isfinite(v) for v in components)
                or any(abs(components[i]) > 1e-9 for i in (1, 2, 3, 4))):
            self.command = None
            self.command_at = None
            self.invalid_command = True
            return
        self.invalid_command = False
        # A release must precede a fresh command; never retain motion while parked.
        if self.brake is True:
            self.command = None
            self.command_at = None
            return
        self.command = (components[0], components[5])
        self.command_at = now

    def set_brake(self, value, now):
        self.brake = bool(value)
        self.brake_at = now
        if self.brake:
            self.command = None
            self.command_at = None
            self.waiting_reason = 'WAITING_INPUTS'
            self.last_input_reset_reason = 'BRAKE_REQUESTED'

    def decide(self, now):
        reason = self.vehicle_reason(now)
        if reason:
            self.invalidate_inputs(cause=reason)
            return Decision(reason)
        if self.brake_at is not None and not 0 <= now - self.brake_at < self.command_timeout:
            self.invalidate_inputs('BRAKE_TIMEOUT')
            return Decision('BRAKE_TIMEOUT')
        if self.command_at is not None and not 0 <= now - self.command_at < self.command_timeout:
            self.invalidate_inputs('COMMAND_TIMEOUT')
            return Decision('COMMAND_TIMEOUT')
        if self.brake is True:
            return Decision('PARKED')
        if self.invalid_command:
            return Decision('INVALID_COMMAND')
        if self.brake_at is None or self.command_at is None:
            return Decision(self.waiting_reason)
        v, w = self.command
        # Common scaling preserves requested curvature at the hardware limits.
        scale = max(1.0, abs(v) / self.linear_limit, abs(w) / self.angular_limit)
        self.waiting_reason = 'WAITING_INPUTS'
        return Decision('ACTIVE_LIMITED' if scale > 1 else 'ACTIVE', v / scale, w / scale, scale > 1)

    def should_enable(self, now):
        return self.vehicle_reason(now) == 'STANDBY'
