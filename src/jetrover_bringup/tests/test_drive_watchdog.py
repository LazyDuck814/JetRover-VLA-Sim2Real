import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from drive_watchdog_core import DriveWatchdog


class DriveWatchdogTests(unittest.TestCase):
    def start(self, command=(0.0, 0.0, 0.5)):
        guard = DriveWatchdog(max_linear_speed=1.0, max_angular_speed=1.0)
        guard.receive_pose((0., 0., 0.), 0.)
        guard.receive_command(command, 0.)
        self.assertEqual(guard.output(0.), command)
        return guard

    def test_transient_fault_recovers_only_after_stable_zero_and_feedback(self):
        guard = self.start()
        guard.fail('odometry_missing_or_stale')
        for i in range(25):
            now = 1 + i * .05
            guard.receive_command((0., 0., 0.), now)
            guard.receive_pose((0., 0., 0.), now)
            self.assertEqual(guard.output(now), (0., 0., 0.))
        self.assertFalse(guard.fault)
        guard.receive_command((.1, 0., 0.), 2.3)
        guard.receive_pose((0., 0., 0.), 2.3)
        self.assertEqual(guard.output(2.3), (.1, 0., 0.))

    def test_nonzero_packets_cannot_rearm_transient_fault(self):
        guard = self.start()
        guard.fail('velocity_command_timeout')
        for i in range(30):
            now = 1 + i * .05
            guard.receive_command((0., 0., .5), now)
            guard.receive_pose((0., 0., 0.), now)
            self.assertEqual(guard.output(now), (0., 0., 0.))
        self.assertTrue(guard.fault)

    def test_tracking_fault_never_auto_clears(self):
        guard = self.start()
        guard.fail('rotation_feedback_not_following_command')
        for i in range(30):
            now = 1 + i * .05
            guard.receive_command((0., 0., 0.), now)
            guard.receive_pose((0., 0., 0.), now)
            guard.output(now)
        self.assertEqual(guard.fault, 'rotation_feedback_not_following_command')

    def test_idle_without_sensors_never_moves(self):
        guard = DriveWatchdog()
        for now in (0., 1., 100.):
            self.assertEqual(guard.output(now), (0., 0., 0.))
        self.assertFalse(guard.fault)

    def test_mission_process_disappears_and_cannot_automatically_resume(self):
        guard = self.start()
        for i in range(1, 12):
            now = i * .05
            guard.receive_pose((0., 0., now * .5), now)
            result = guard.output(now)
        self.assertEqual(result, (0., 0., 0.))
        self.assertEqual(guard.fault, 'velocity_command_timeout')
        guard.receive_command((0., 0., .5), .6)
        guard.receive_pose((0., 0., .3), .6)
        self.assertEqual(guard.output(.6), (0., 0., 0.))

    def test_recent_commands_do_not_hide_stale_odometry(self):
        guard = self.start()
        for i in range(1, 12):
            now = i * .05
            guard.receive_command((0., 0., .5), now)
            result = guard.output(now)
        self.assertEqual(result, (0., 0., 0.))
        self.assertEqual(guard.fault, 'odometry_missing_or_stale')

    def test_rotation_with_stationary_feedback_stops_before_old_five_second_warning(self):
        guard = self.start()
        for i in range(1, 35):
            now = i * .05
            guard.receive_command((0., 0., .5), now)
            guard.receive_pose((0., 0., 0.), now)
            result = guard.output(now)
        self.assertEqual(result, (0., 0., 0.))
        self.assertEqual(guard.fault, 'rotation_feedback_not_following_command')

    def test_translation_without_progress_stops(self):
        guard = self.start((.1, 0., 0.))
        for i in range(1, 35):
            now = i * .05
            guard.receive_command((.1, 0., 0.), now)
            guard.receive_pose((0., 0., 0.), now)
            guard.output(now)
        self.assertEqual(guard.fault, 'translation_feedback_not_following_command')

    def test_valid_rotation_including_pi_wrap_keeps_running(self):
        guard = DriveWatchdog(max_linear_speed=1.0, max_angular_speed=1.0)
        for i in range(120):
            now = i * .05
            angle = math.atan2(math.sin(3.1 + now * .5), math.cos(3.1 + now * .5))
            guard.receive_command((0., 0., .5), now)
            guard.receive_pose((0., 0., angle), now)
            self.assertEqual(guard.output(now), (0., 0., .5))
        self.assertFalse(guard.fault)

    def test_stalled_executor_stops_even_if_callbacks_arrive_on_resume(self):
        guard = self.start()
        guard.receive_command((0., 0., .5), 1.)
        guard.receive_pose((0., 0., .5), 1.)
        self.assertEqual(guard.output(1.), (0., 0., 0.))
        self.assertEqual(guard.fault, 'watchdog_timer_stalled')

    def test_nan_and_infinite_commands_never_pass(self):
        for value in (math.nan, math.inf, -math.inf):
            guard = self.start((0., 0., 0.))
            guard.receive_command((0., 0., value), .1)
            self.assertEqual(guard.output(.1), (0., 0., 0.))
            self.assertEqual(guard.fault, 'invalid_velocity_command')

    def test_zero_command_stops_without_waiting_for_timeout(self):
        guard = self.start()
        guard.receive_command((0., 0., 0.), .1)
        self.assertEqual(guard.output(.1), (0., 0., 0.))
        self.assertFalse(guard.fault)

    def test_motion_without_any_odometry_is_rejected(self):
        guard = DriveWatchdog()
        guard.receive_command((.1, 0., 0.), 0.)
        self.assertEqual(guard.output(0.), (0., 0., 0.))
        self.assertEqual(guard.fault, 'odometry_missing_or_stale')

    def test_hardware_limits_bound_simulation_speed_commands(self):
        guard = DriveWatchdog()
        guard.receive_pose((0., 0., 0.), 0.)
        guard.receive_command((.3, 0., -1.), 0.)
        self.assertEqual(guard.output(0.), (.14, 0., -.55))
        self.assertEqual(guard.requested_command, (.3, 0., -1.))

    def test_mecanum_diagonal_speed_is_limited_by_magnitude(self):
        guard = DriveWatchdog()
        guard.receive_pose((0., 0., 0.), 0.)
        guard.receive_command((.14, .14, .1), 0.)
        x, y, angular = guard.output(0.)
        self.assertAlmostEqual(math.hypot(x, y), .14)
        self.assertAlmostEqual(x, y)
        self.assertEqual(angular, .1)

    def test_slow_approach_commands_are_preserved(self):
        guard = DriveWatchdog()
        guard.receive_pose((0., 0., 0.), 0.)
        guard.receive_command((.03, 0., .18), 0.)
        self.assertEqual(guard.output(0.), (.03, 0., .18))

    def test_slow_stationary_approach_accumulates_enough_evidence_to_stop(self):
        guard = self.start((.03, 0., 0.))
        for i in range(1, 45):
            now = i * .05
            guard.receive_command((.03, 0., 0.), now)
            guard.receive_pose((0., 0., 0.), now)
            result = guard.output(now)
        self.assertEqual(result, (0., 0., 0.))
        self.assertEqual(guard.fault, 'translation_feedback_not_following_command')


if __name__ == '__main__':
    unittest.main()
