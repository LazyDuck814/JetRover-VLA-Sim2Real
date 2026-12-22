"""Monotonic-time command expiry and odometry progress checks."""
import math


class DriveWatchdog:
    TRANSIENT = {'velocity_command_timeout', 'odometry_missing_or_stale', 'watchdog_timer_stalled'}

    def __init__(self, command_timeout=0.5, feedback_timeout=0.5, progress_window=1.5,
                 max_linear_speed=0.14, max_angular_speed=0.55):
        if not all(math.isfinite(v) and v > 0 for v in
                   (command_timeout, feedback_timeout, progress_window, max_linear_speed, max_angular_speed)):
            raise ValueError('Watchdog limits must be finite and positive')
        self.command_timeout = command_timeout
        self.feedback_timeout = feedback_timeout
        self.progress_window = progress_window
        self.max_linear_speed, self.max_angular_speed = max_linear_speed, max_angular_speed
        self.requested_command = (0.0, 0.0, 0.0)
        self.command = (0.0, 0.0, 0.0)
        self.command_time = None
        self.pose = None
        self.pose_time = None
        self.fault = ''
        self.recovery_since = None
        self.moving = False
        self.previous_time = None
        self.previous_pose = None
        self.reset_window()

    def reset_window(self):
        self.elapsed = self.expected_distance = self.expected_rotation = 0.0
        self.distance = self.rotation = 0.0

    def fail(self, reason):
        if not self.fault:
            self.fault = reason

    def receive_command(self, values, now):
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            self.fail('invalid_velocity_command')
            return
        self.requested_command = tuple(values)
        x, y, angular = values
        speed = math.hypot(x, y)
        if speed > self.max_linear_speed:
            x, y = x * self.max_linear_speed / speed, y * self.max_linear_speed / speed
        self.command = (x, y, max(-self.max_angular_speed, min(self.max_angular_speed, angular)))
        self.command_time = now

    def receive_pose(self, pose, now):
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            self.fail('invalid_odometry')
            return
        self.pose = tuple(pose)
        self.pose_time = now

    def output(self, now):
        zero = (0.0, 0.0, 0.0)
        fresh_command = self.command_time is not None and 0 <= now - self.command_time <= self.command_timeout
        fresh_pose = self.pose_time is not None and 0 <= now - self.pose_time <= self.feedback_timeout
        requested = any(abs(v) > 1e-6 for v in self.command)
        # Require a fresh stream of zero commands and odometry for one second.
        # A resumed nonzero packet alone must never restart a stopped robot.
        if self.fault in self.TRANSIENT:
            if fresh_command and fresh_pose and not requested:
                if self.recovery_since is None:
                    self.recovery_since = now
                if now - self.recovery_since >= 1.:
                    self.fault = ''
                    self.recovery_since = None
                    self.reset_window()
            else:
                self.recovery_since = None

        if not fresh_command:
            if self.moving:
                self.fail('velocity_command_timeout')
            result = zero
        elif requested and not fresh_pose:
            self.fail('odometry_missing_or_stale')
            result = zero
        else:
            result = self.command

        dt = None if self.previous_time is None else now - self.previous_time
        if self.moving and (dt is None or dt < 0 or dt > self.command_timeout):
            self.fail('watchdog_timer_stalled')
        if self.moving and requested and not self.fault and fresh_pose and dt is not None:
            self.elapsed += dt
            self.expected_distance += math.hypot(
                self.previous_output[0], self.previous_output[1]) * dt
            self.expected_rotation += abs(self.previous_output[2]) * dt
            if self.previous_pose is not None:
                self.distance += math.hypot(self.pose[0] - self.previous_pose[0],
                                            self.pose[1] - self.previous_pose[1])
                delta = self.pose[2] - self.previous_pose[2]
                self.rotation += abs(math.atan2(math.sin(delta), math.cos(delta)))
            if self.elapsed >= self.progress_window:
                if self.expected_rotation >= 0.25 and self.rotation < 0.01:
                    self.fail('rotation_feedback_not_following_command')
                elif self.expected_distance >= 0.05 and self.distance < 0.005:
                    self.fail('translation_feedback_not_following_command')
                if not self.fault and (self.distance >= 0.005 or self.rotation >= 0.01
                                       or self.expected_distance >= 0.05 or self.expected_rotation >= 0.25):
                    self.reset_window()
        else:
            self.reset_window()

        if self.fault:
            result = zero
        self.moving = any(abs(v) > 1e-6 for v in result)
        self.previous_output = result
        self.previous_time, self.previous_pose = now, self.pose
        return result
