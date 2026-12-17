"""Independent motion checks for reacquiring GNSS after losing INS samples."""

from bisect import bisect_left, bisect_right
from collections import deque
import math


MAX_ANCHOR_AGE_SEC = 8.0
WHEEL_MAX_GAP_SEC = 0.25
NDT_MAX_GAP_SEC = 0.35
NDT_MAX_AGE_SEC = 0.50
STATIONARY_SEC = 0.35
STATIONARY_SPEED_MPS = 0.06
STATIONARY_YAW_RATE_RADPS = 0.10
MAX_WHEEL_SPEED_MPS = 3.0
MAX_WHEEL_YAW_RATE_RADPS = 1.5
WHEEL_NDT_TOLERANCE_M = 0.50
HEADING_TOLERANCE_RAD = 0.20


def angle_delta(new, old):
    return math.remainder(new - old, 2 * math.pi)


def interval(samples, start, end, max_gap, heading=False):
    """Clip a continuous series to two interpolated endpoints."""
    stamps = [stamp for stamp, _ in samples]
    left = bisect_right(stamps, start) - 1
    right = bisect_left(stamps, end)
    if start >= end or left < 0 or right == len(stamps):
        return None
    points = list(samples)[left:right + 1]
    if any(b[0] - a[0] > max_gap for a, b in zip(points, points[1:])):
        return None

    def at(a, b, stamp):
        fraction = (stamp - a[0]) / (b[0] - a[0])
        values = tuple(x + fraction * (y - x) for x, y in zip(a[1], b[1]))
        if heading:
            values = (*values[:3], a[1][3] + fraction * angle_delta(b[1][3], a[1][3]))
        return stamp, values

    first = points[0] if points[0][0] == start else at(*points[:2], start)
    last = points[-1] if points[-1][0] == end else at(*points[-2:], end)
    return [first, *[p for p in points if start < p[0] < end], last]


class GnssGapRecovery:
    """Compare GNSS movement with NDT and wheel motion from a trusted fix."""

    def __init__(self, confirmation_samples):
        self.confirmation_samples = confirmation_samples
        self.anchor = None
        self.ndt = deque(maxlen=160)
        self.wheel = deque(maxlen=160)
        self.candidate = None
        self.confirmations = 0

    def reset_candidate(self):
        self.candidate = None
        self.confirmations = 0

    def accept(self, stamp, position, yaw):
        self.anchor = (stamp, position, yaw)
        self.reset_candidate()

    def add_ndt(self, stamp, pose):
        if math.isfinite(stamp) and stamp > 0 and all(map(math.isfinite, pose)):
            if not self.ndt or stamp > self.ndt[-1][0]:
                self.ndt.append((stamp, pose))
        else:
            self.ndt.clear()
            self.reset_candidate()

    def add_wheel(self, stamp, speed, yaw_rate):
        if (math.isfinite(stamp) and stamp > 0 and abs(speed) <= MAX_WHEEL_SPEED_MPS and
                abs(yaw_rate) <= MAX_WHEEL_YAW_RATE_RADPS):
            if not self.wheel or stamp > self.wheel[-1][0]:
                self.wheel.append((stamp, (speed, yaw_rate)))
        else:
            self.wheel.clear()
            self.reset_candidate()

    def stationary_motion(self, stamp):
        if self.anchor is None or not 0 < stamp - self.anchor[0] <= MAX_ANCHOR_AGE_SEC:
            return None
        ndt_samples = [sample for sample in self.ndt if sample[0] <= stamp]
        wheel_samples = [sample for sample in self.wheel if sample[0] <= stamp]
        if not ndt_samples or not wheel_samples:
            return None
        start, _, _ = self.anchor
        ndt_stamp = ndt_samples[-1][0]
        wheel_stamp = wheel_samples[-1][0]
        if stamp - ndt_stamp > NDT_MAX_AGE_SEC or stamp - wheel_stamp > WHEEL_MAX_GAP_SEC:
            return None

        end = min(ndt_stamp, wheel_stamp)
        stopped = interval(wheel_samples, end - STATIONARY_SEC, wheel_stamp, WHEEL_MAX_GAP_SEC)
        if stopped is None or any(abs(v) > STATIONARY_SPEED_MPS or abs(w) > STATIONARY_YAW_RATE_RADPS
                                  for _, (v, w) in stopped):
            return None
        ndt = interval(ndt_samples, start, end, NDT_MAX_GAP_SEC, heading=True)
        wheel = interval(wheel_samples, start, end, WHEEL_MAX_GAP_SEC)
        if ndt is None or wheel is None:
            return None

        for (a, p), (b, q) in zip(ndt, ndt[1:]):
            dt = b - a
            if (math.dist(p[:2], q[:2]) > MAX_WHEEL_SPEED_MPS * dt + 0.15 or
                    abs(angle_delta(q[3], p[3])) > MAX_WHEEL_YAW_RATE_RADPS * dt + 0.12):
                return None

        first, last = ndt[0][1], ndt[-1][1]
        dx, dy, dz = (b - a for a, b in zip(first[:3], last[:3]))
        x, y, yaw = 0.0, 0.0, first[3]
        for (a, (v0, w0)), (b, (v1, w1)) in zip(wheel, wheel[1:]):
            ds, dtheta = (v0 + v1) * (b - a) * 0.5, (w0 + w1) * (b - a) * 0.5
            x += ds * math.cos(yaw + 0.5 * dtheta)
            y += ds * math.sin(yaw + 0.5 * dtheta)
            yaw += dtheta
        if (math.hypot(dx - x, dy - y) > WHEEL_NDT_TOLERANCE_M or
                abs(angle_delta(last[3], yaw)) > HEADING_TOLERANCE_RAD):
            return None

        # Align the map and ENU at the last trusted GNSS position and heading.
        rotation = angle_delta(self.anchor[2], first[3])
        c, s = math.cos(rotation), math.sin(rotation)
        return c * dx - s * dy, s * dx + c * dy, dz, last[3] + rotation

    def confirm(self, stamp, offset, yaw, horizontal_limit, vertical_limit):
        motion = self.stationary_motion(stamp)
        if (motion is None or math.dist(offset[:2], motion[:2]) > horizontal_limit or
                abs(offset[2] - motion[2]) > vertical_limit or
                abs(angle_delta(yaw, motion[3])) > HEADING_TOLERANCE_RAD):
            self.reset_candidate()
            return False

        if self.candidate is not None:
            previous_stamp, previous = self.candidate
            if (not 0 < stamp - previous_stamp <= 0.15 or
                    math.dist(offset[:2], previous[:2]) > 0.10 or abs(offset[2] - previous[2]) > 0.15):
                self.reset_candidate()
        self.candidate = (stamp, offset)
        self.confirmations += 1
        return self.confirmations >= self.confirmation_samples
