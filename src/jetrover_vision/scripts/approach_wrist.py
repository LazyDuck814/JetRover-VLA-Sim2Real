"""Wrist transition gated by measured joint position and new camera frames."""
import math

from approach_status import frame_stamp_ns


class ApproachWrist:
    STEP_RAD = math.radians(2.)
    TOLERANCE_RAD = .012
    MAX_FEEDBACK_AGE_NS = 600_000_000
    RETRY_NS = 600_000_000
    SETTLE_NS = 100_000_000
    VISIBILITY_HOLD_NS = 500_000_000

    def __init__(self, goal, base_stop_x, image_margin, clock_slop_ns=0, *, settle_ns=SETTLE_NS, start_x=None):
        self.start_x = start_x
        # Finish the tilt halfway through the approach window, leaving travel for the servo.
        self.finish_x = (start_x + base_stop_x) / 2 if start_x is not None else None
        self.start_position = None
        self.finish_tilt = False
        self.settle_ns = settle_ns
        self.clock_slop_ns = clock_slop_ns
        self.goal = goal
        self.base_stop_x = base_stop_x
        self.image_margin = image_margin
        self.feedback = None
        self.command = None
        self.command_ns = 0
        self.settled_ns = None
        self.last_visible = None
        self.last_seen_ns = None

    def observe_joint(self, position, stamp_ns):
        if not math.isfinite(position) or stamp_ns <= 0:
            return
        if self.feedback is not None and stamp_ns <= self.feedback[0]:
            return
        self.feedback = stamp_ns, position
        target = self.goal if self.command is None else self.command
        if abs(position - target) <= self.TOLERANCE_RAD and stamp_ns >= self.command_ns:
            if self.settled_ns is None:
                self.settled_ns = stamp_ns + self.settle_ns
        else:
            self.settled_ns = None

    def fresh_feedback(self, now_ns):
        return (self.feedback is not None
                and -self.clock_slop_ns <= now_ns - self.feedback[0] <= self.MAX_FEEDBACK_AGE_NS)

    def can_advance(self, status):
        base_x = status.get('base_forward_m')
        return (not self.finish_tilt and status['depth_valid'] and isinstance(base_x, (int, float))
                and base_x > self.base_stop_x)

    def next_command(self, status, now_ns, aligned):
        if status['found']:
            self.last_seen_ns = now_ns
        if not self.fresh_feedback(now_ns):
            return None
        _, position = self.feedback
        if not status['found']:
            if self.last_visible is None or now_ns - self.last_seen_ns < self.VISIBILITY_HOLD_NS:
                return None
            if (self.command != self.last_visible or
                    (abs(position - self.last_visible) > self.TOLERANCE_RAD
                     and now_ns - self.command_ns >= self.RETRY_NS)):
                return self.set_command(self.last_visible, now_ns)
            return None
        if self.start_x is not None:
            return self.distance_command(status, position, now_ns)
        if not aligned:
            return None
        # Tilting down moves the target up in the image. Advance first near the top.
        if (position < self.goal - self.TOLERANCE_RAD and self.can_advance(status)
                and status['box'][1] < status['height'] * self.image_margin
                and not self.near_bottom(status)):
            return None
        stamp = frame_stamp_ns(status)
        if self.command is None:
            if abs(position - self.goal) <= self.TOLERANCE_RAD:
                return None
            if stamp < self.feedback[0] - self.MAX_FEEDBACK_AGE_NS:
                return None
        elif self.settled_ns is None:
            if stamp >= self.command_ns and now_ns - self.command_ns >= self.RETRY_NS:
                return self.set_command(self.command, now_ns)
            return None
        elif stamp < self.settled_ns:
            return None
        self.last_visible = position
        remaining = self.goal - position
        # A settled intermediate step can also be inside the goal tolerance.
        if self.command == self.goal and abs(remaining) <= self.TOLERANCE_RAD:
            return None
        step = min(abs(remaining), self.STEP_RAD)
        target = self.goal if abs(remaining) <= self.STEP_RAD + self.TOLERANCE_RAD else position + math.copysign(step, remaining)
        return self.set_command(target, now_ns)

    def distance_command(self, status, position, now_ns):
        if abs(position - self.goal) <= self.TOLERANCE_RAD:
            return None
        x = status.get('base_forward_m')
        if not self.finish_tilt and self.command != self.goal:
            if not status['depth_valid'] or x is None or x <= 0:
                return None
            self.finish_tilt = x <= self.base_stop_x or self.near_bottom(status)
        if self.start_position is None:
            self.start_position = position
        if self.finish_tilt or self.command == self.goal:
            target = self.goal
        else:
            if x >= self.start_x or status['box'][1] < status['height'] * self.image_margin:
                return None
            progress = min(1., (self.start_x - x) / (self.start_x - self.finish_x))
            target = self.start_position + progress * (self.goal - self.start_position)
            if abs(target - self.goal) <= self.TOLERANCE_RAD:
                target = self.goal
        # A newer, closer target supersedes an intermediate command still in flight.
        if self.command is not None and abs(self.goal - target) >= abs(self.goal - self.command):
            if self.settled_ns is not None or now_ns - self.command_ns < self.RETRY_NS:
                return None
            target = self.command
        if abs(self.goal - target) >= abs(self.goal - position):
            return None
        self.last_visible = target
        return self.set_command(target, now_ns)

    def set_command(self, target, now_ns):
        self.command, self.command_ns = target, now_ns
        self.settled_ns = None
        return target

    def near_bottom(self, status):
        return status['box'][3] > status['height'] * (1 - self.image_margin)

    def constrain_range(self, status, now_ns):
        """Preserve RGB alignment while limiting forward motion and grasp handover."""
        if not status['found']:
            return dict(status, depth_valid=False, reached=False)
        if not self.fresh_feedback(now_ns):
            return dict(status, depth_valid=False, reached=False, wrist_ready=False,
                        range_block='wrist_feedback_stale')
        _, position = self.feedback
        at_goal = abs(position - self.goal) <= self.TOLERANCE_RAD
        if self.start_x is not None and at_goal:
            return dict(status, wrist_ready=True)
        if at_goal and self.settled_ns is not None and (self.command is None or self.command == self.goal):
            depth_stamp = status.get('depth_stamp_ns')
            if (frame_stamp_ns(status) >= self.settled_ns and isinstance(depth_stamp, int)
                    and depth_stamp >= self.settled_ns):
                return dict(status, wrist_ready=True)
        can_advance = not at_goal and self.can_advance(status) and not self.near_bottom(status)
        reason = 'fresh_depth_after_wrist_settle' if at_goal else 'wrist_goal_pending'
        return dict(status, depth_valid=can_advance, reached=False, wrist_ready=False,
                    range_block=None if can_advance else reason)
