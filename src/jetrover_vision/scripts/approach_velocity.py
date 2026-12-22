"""Rate-limit velocity commands in simulation seconds (no ROS dependency)."""
import math


class TurnRest:
    """Require zero drive commands and fresh, quiet gyro feedback after a turn."""

    ZERO_HOLD_NS = 450_000_000
    QUIET_NS = 200_000_000
    MAX_SAMPLE_GAP_NS = 150_000_000
    MAX_YAW_RATE = .025

    def __init__(self, *, hold_ns=ZERO_HOLD_NS, quiet_ns=QUIET_NS, clock_slop_ns=0):
        self.hold_ns, self.quiet_ns = hold_ns, quiet_ns
        self.clock_slop_ns = clock_slop_ns
        self.reset()

    def reset(self):
        self.started_ns = self.quiet_since_ns = self.last_ns = None

    def start(self, stamp_ns):
        self.reset()
        self.started_ns = stamp_ns

    def observe(self, stamp_ns, yaw_rate):
        if self.started_ns is None or stamp_ns < self.started_ns:
            return
        if self.last_ns is not None:
            if stamp_ns <= self.last_ns:
                return
            if stamp_ns - self.last_ns > self.MAX_SAMPLE_GAP_NS:
                self.quiet_since_ns = None
        self.last_ns = stamp_ns
        if not math.isfinite(yaw_rate) or abs(yaw_rate) > self.MAX_YAW_RATE:
            self.quiet_since_ns = None
        elif self.quiet_since_ns is None:
            self.quiet_since_ns = stamp_ns

    def settled_at(self, now_ns):
        if self.quiet_since_ns is None or not -self.clock_slop_ns <= now_ns - self.last_ns <= self.MAX_SAMPLE_GAP_NS:
            return None
        ready_ns = max(self.started_ns + self.hold_ns, self.quiet_since_ns + self.quiet_ns)
        return ready_ns if min(now_ns, self.last_ns) >= ready_ns else None


def stopping_speed(remaining, maximum, acceleration):
    """Start braking before target X; reserve margin for observation delay."""
    return min(maximum, .7 * math.sqrt(2 * acceleration * max(0., remaining)))


def depth_approach_speed(remaining, maximum, slowdown_distance, crawl_speed=None):
    """Slow down before the target, with a crawl speed to cross the last millimetres."""
    if remaining <= 0.:
        return 0.
    minimum = maximum * .25 if crawl_speed is None else crawl_speed
    return min(maximum, max(minimum, maximum * remaining / slowdown_distance))


def turn_approach_speed(error_ratio, center_margin, turn_speed, align_speed, minimum=0.):
    """Slow the turn as the horizontal image error approaches the center band."""
    if error_ratio <= center_margin:
        return 0.
    near_speed = min(align_speed, turn_speed)
    near_band = center_margin + .04
    if error_ratio < near_band:
        fraction = (error_ratio - center_margin) / (near_band - center_margin)
        return max(minimum, near_speed * (.5 + .5 * fraction))
    fraction = min(1., (error_ratio - near_band) / near_band)
    return near_speed + (turn_speed - near_speed) * fraction


def ramp_velocity(current, target, dt, linear_accel=.2, angular_accel=3.):
    if not all(math.isfinite(v) for v in (*current, *target, dt, linear_accel, angular_accel)):
        raise ValueError('Velocity/rate must be finite')
    if dt < 0 or linear_accel <= 0 or angular_accel <= 0:
        raise ValueError('Invalid time or acceleration')
    dt = min(dt, .05)
    return tuple(c + max(-a * dt, min(a * dt, t - c))
                 for c, t, a in zip(current, target, (linear_accel, angular_accel)))
