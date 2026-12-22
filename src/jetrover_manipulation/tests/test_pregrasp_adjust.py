import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
import pregrasp_adjust as adjust
from place_geometry import FloorGuard


class PreGraspTests(unittest.TestCase):
    def test_trigger_only_after_open_away_and_close_request_once(self):
        control = adjust.PreGraspAdjust()
        home = np.r_[control.home, 1.5]
        closing = home.copy()
        closing[5] = .9
        self.assertFalse(control.trigger(home, home, closing))
        away = home.copy()
        away[1] = 1.35
        self.assertFalse(control.trigger(away, away, away))
        closing = away.copy()
        closing[5] = 1.34
        self.assertTrue(control.trigger(away, away, closing))
        control.used = True
        self.assertFalse(control.trigger(away, away, closing))

    def test_small_open_phase_fluctuations_do_not_trigger(self):
        c = adjust.PreGraspAdjust()
        q = np.r_[c.home, 1.5]
        q[1] = 1.3
        target = q.copy()
        target[5] = 1.4
        self.assertFalse(c.trigger(q, q, target))
        target[5] = 1.34
        self.assertTrue(c.trigger(q, q, target))

    def test_recorded_and_logged_poses_shift_xyz_without_tilting(self):
        guard = FloorGuard(minimum=.001)
        for yaw in (-.08, 0., .08):
            for q in ([yaw, 1.4023, .8258, .9134, 0., 1.5],
                      [yaw, 1.3564, .7762, 1.0291, -.0365, 1.5]):
                start = np.array(q)
                corrected, detail = adjust.PreGraspAdjust().plan(start)
                np.testing.assert_allclose(detail['delta_xyz_m'], [-.006, 0., -.005], atol=.0002)
                before = guard.gripper_pose(start)
                after = guard.gripper_pose(corrected)
                np.testing.assert_allclose(before[:3, :3], after[:3, :3], atol=.001)
                self.assertEqual(corrected[5], 1.5)
                self.assertGreaterEqual(detail['minimum_floor_clearance_m'], .001)

    def test_bias_is_zero_before_adjust_and_fades_at_home(self):
        c = adjust.PreGraspAdjust()
        q = np.array([0., 1.4023, .8258, .9134, 0., 1.5])
        np.testing.assert_array_equal(c.corrected_target(q), q)
        end, _ = c.plan(q)
        np.testing.assert_allclose(c.corrected_target(q), end)
        home = np.r_[c.home, .5]
        np.testing.assert_array_equal(c.corrected_target(home), home)
        middle = q.copy()
        middle[:5] = (q[:5] + c.home) / 2
        np.testing.assert_allclose(c.corrected_target(middle)[:5], middle[:5] + c.bias / 2)

    def test_open_shift_close_commands_are_ordered_and_rate_limited(self):
        q = np.array([0., 1.4023, .8258, .9134, 0., 1.5])
        c = adjust.PreGraspAdjust()
        end, _ = c.plan(q)
        node = Mock()
        events = []
        sent = []
        stamp = 0

        def snapshot():
            nonlocal stamp
            stamp += 40_000_000
            actual = sent[-1].copy() if sent else q.copy()
            return None, actual, stamp
        node.snapshot.side_effect = snapshot
        node.command.side_effect = lambda q, t: sent.append(q.copy())
        rates = np.array([.5, 1.3, .9, .7, .7, 1.5])
        def limit(target, last, dt): return last + np.clip(target - last, -rates * dt, rates * dt)
        initial = q.copy()
        initial[5] = 1.1
        with patch.object(adjust.time, 'monotonic', return_value=0.):
            result = adjust.execute_adjust(node, initial, q, end, limit, events.append)
        phases = list(dict.fromkeys(e['phase'] for e in events if e['event'] == 'pregrasp_command'))
        self.assertEqual(phases, ['open', 'shift', 'close'])
        for e in events:
            if e.get('phase') == 'shift':
                self.assertEqual(e['sent'][5], 1.5)
        np.testing.assert_allclose(result[:5], end[:5])
        self.assertAlmostEqual(result[5], .5)
        for previous, current in zip([initial] + sent[:-1], sent):
            self.assertTrue(np.all(np.abs(current - previous) <= rates * .05 + 1e-8))

    def test_measured_close_delay_keeps_arm_fixed_and_failure_never_lifts(self):
        q = np.array([0., 1.4023, .8258, .9134, 0., 1.5])
        end, _ = adjust.PreGraspAdjust().plan(q)
        for reaches_range in (True, False):
            node = Mock()
            stamp = 0
            sent = []
            events = []
            closed_command = None

            def snapshot():
                nonlocal stamp
                stamp += 40_000_000
                actual = sent[-1].copy() if sent else q.copy()
                if closed_command is not None:
                    actual[5] = .60 if reaches_range and stamp - \
                        closed_command >= 800_000_000 else .9
                return None, actual, stamp

            def command(target, now):
                nonlocal closed_command
                sent.append(target.copy())
                if target[5] <= .500001 and closed_command is None:
                    closed_command = now
            node.snapshot.side_effect = snapshot
            node.command.side_effect = command

            def limit(target, last, dt):
                rates = np.array([.5, 1.3, .9, .7, .7, 1.5]) * dt
                return last + np.clip(target - last, -rates, rates)
            with patch.object(adjust.time, 'monotonic', return_value=0.):
                if reaches_range:
                    result = adjust.execute_adjust(node, q, q, end, limit, events.append)
                    self.assertGreaterEqual(stamp - closed_command, 1_000_000_000)
                    self.assertAlmostEqual(result[5], .5)
                    self.assertEqual(events[-1]['event'], 'pregrasp_closed')
                else:
                    with self.assertRaises(adjust.PreGraspIncomplete) as caught:
                        adjust.execute_adjust(node, q, q, end, limit, events.append)
                    self.assertAlmostEqual(caught.exception.last_target[5], .5)
            for event in events:
                if event.get('phase') == 'close':
                    np.testing.assert_allclose(event['sent'][:5], end[:5])


if __name__ == '__main__':
    unittest.main()
