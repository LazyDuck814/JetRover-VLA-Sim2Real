"""Return handover tests without importing ROS or a policy model."""
import ast
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import numpy as np


SOURCE = Path(__file__).resolve().parents[1] / 'scripts/grasp_client.py'
sys.path.insert(0, str(SOURCE.parent))
from grasp_descent import fingertip

HOME = np.array([0., -.837, 2.0365, 1.1917, 0.])


class ReturnHoldTests(unittest.TestCase):
    def setUp(self):
        tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
        names = {'ReturnHold', 'RealGraspMotion', 'hold_returned_pose', 'limit_target'}
        nodes = [n for n in tree.body if isinstance(
            n, (ast.ClassDef, ast.FunctionDef)) and n.name in names]
        self.ns = {'np': np, 'HOME': HOME, 'GRIPPER_MAX': 1.5, 'GRIP_HOLD_RAD': .5,
                   'REAL_JOINT1_RAD': np.deg2rad(-1.2),
                   'MAX_TARGET_SPEED': np.array([.5, 1.3, .9, .7, .7, 1.5]),
                   'fingertip': fingertip, 'time': Mock()}
        self.ns['time'].monotonic.return_value = 0.
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), 'exec'), self.ns)
        self.detector = self.ns['ReturnHold']()

    def test_real_does_not_latch_an_unconfirmed_policy_close(self):
        hold = self.ns['ReturnHold'](.5, retain_close=True)
        q = np.r_[HOME, 1.5]
        hold.ready(q, q)
        q[2] -= .4
        hold.ready(q, q)
        self.assertEqual(hold.control_target(np.r_[q[:5], .55])[5], .55)
        self.assertEqual(hold.control_target(q)[5], 1.5)
        self.assertFalse(hold.closed)

    def test_real_assist_requires_sustained_close_and_measured_motion(self):
        motion = self.ns['RealGraspMotion']()
        for _ in range(6):
            self.assertFalse(motion.assist_ready(.6, 1.2, .68))
        self.assertFalse(motion.assist_ready(.95, .75, .68))
        for _ in range(5):
            self.assertFalse(motion.assist_ready(.6, .75, .68))
        self.assertTrue(motion.assist_ready(.6, .75, .68))
        self.assertFalse(motion.assist_ready(.6, .62, .68))

    def test_real_close_waits_for_measured_grasp_height(self):
        motion = self.ns['RealGraspMotion']()
        too_high = np.array([-.017, 1.391, .599, 1.248, .134, 1.08])
        at_cube = np.array([-.017, 1.483, .486, 1.198, .142, .712])
        self.assertGreater(fingertip(too_high)[1], .04)
        self.assertLess(fingertip(at_cube)[1], .04)
        self.assertFalse(motion.can_close(too_high, .5))
        self.assertFalse(motion.can_close(at_cube, 1.5))
        self.assertFalse(motion.can_close(too_high, .5))
        self.assertTrue(motion.can_close(at_cube, .5))
        self.assertTrue(motion.can_close(too_high, .5))
        motion.reset()
        self.assertFalse(motion.can_close(too_high, .5))

    def test_real_arm_does_not_lift_while_gripper_is_still_closing(self):
        motion = self.ns['RealGraspMotion']()
        actual = np.array([0., 1.35, .9, .89, .03, .95])
        sent = actual.copy()
        lift = np.array([0., 1.20, .85, 1.09, 0., .8])
        held = motion.hold_while_closing(lift, actual, sent, 0)
        np.testing.assert_array_equal(held[:4], actual[:4])
        self.assertEqual(held[4], lift[4])
        self.assertEqual(held[5], .8)
        actual[5] = .64
        np.testing.assert_array_equal(motion.hold_while_closing(lift, actual, sent, 1), lift)

    def test_real_arm_can_lift_when_cube_stops_gripper_above_empty_close(self):
        motion = self.ns['RealGraspMotion']()
        actual = np.array([0., 1.35, .9, .89, 0., .67])
        sent = actual.copy()
        sent[5] = .5
        lift = np.array([0., 1.20, .85, 1.09, 0., .5])
        held = motion.hold_while_closing(lift, actual, sent, 0)
        np.testing.assert_array_equal(held[:5], actual[:5])
        np.testing.assert_array_equal(motion.hold_while_closing(lift, actual, sent, 450_000_000), lift)
        np.testing.assert_array_equal(motion.hold_while_closing(lift, actual, sent, 460_000_000), lift)

    def test_initial_open_home_does_not_finish(self):
        q = np.r_[HOME, 1.5]
        for _ in range(10):
            self.assertFalse(self.detector.ready(q, q))

    def test_real_gripper_ignores_close_predictions_during_initial_opening(self):
        hold = self.ns['ReturnHold'](.5, retain_close=True)
        actual = np.r_[HOME, .5]
        target = actual.copy()
        for grip in (.5, 1.15, 1.47):
            actual[5] = grip
            self.assertFalse(hold.ready(actual, target))
            self.assertEqual(hold.control_target(target)[5], 1.5)
        actual[1] += .4
        hold.ready(actual, target)
        target[5] = .8
        self.assertEqual(hold.control_target(target)[5], .8)

    def test_close_then_actual_and_commanded_home_required(self):
        opened = np.r_[HOME, 1.5]
        away = opened.copy()
        away[1] += .5
        closed = away.copy()
        closed[5] = .5
        self.assertFalse(self.detector.ready(opened, opened))
        self.assertFalse(self.detector.ready(away, away))
        self.assertFalse(self.detector.ready(closed, closed))
        home = np.r_[HOME, .5]
        self.assertFalse(self.detector.ready(home, closed))
        self.assertFalse(self.detector.ready(closed, home))
        self.assertTrue(self.detector.ready(home, home))

    def test_home_without_previous_closing_does_not_finish(self):
        q = np.r_[HOME, 1.5]
        self.detector.ready(q, q)
        away = q.copy()
        away[1] += .5
        self.detector.ready(away, away)
        q[5] = .66
        self.assertFalse(self.detector.ready(q, q))

    def test_real_home_uses_measured_pose_and_sends_one_hold_command(self):
        detector = self.ns['ReturnHold'](.5, retain_close=True)
        home = np.r_[HOME, .5]
        self.assertFalse(detector.ready(home, home))
        away = np.r_[HOME, 1.5]
        away[1] += .5
        self.assertFalse(detector.ready(away, away))
        closed = away.copy()
        closed[5] = .55
        self.assertFalse(detector.ready(closed, away))
        self.assertTrue(detector.ready(home, closed))

        node = Mock(environment='real')
        home[0] = .04
        home[4] = .03
        hold = self.ns['hold_returned_pose'](node, closed, home, 42, lambda _: None, .5)
        node.snapshot.assert_not_called()
        node.command.assert_called_once()
        np.testing.assert_allclose(hold, np.r_[np.deg2rad(-1.2), home[1:4], 0., home[5]])

    def test_isaac_keeps_all_six_policy_targets_before_measured_lift(self):
        opened = np.r_[HOME, 1.5]
        self.detector.ready(opened, opened)
        away = opened.copy()
        away[1] += .5
        self.detector.ready(away, away)
        np.testing.assert_array_equal(self.detector.control_target(away), away)
        closed = away.copy()
        closed[5] = .51
        self.assertFalse(self.detector.ready(closed, closed))
        for grip in (.5129, .6038, .6617, .7844, 1.382):
            predicted = closed.copy()
            predicted[1] -= .1
            predicted[5] = grip
            controlled = self.detector.control_target(predicted)
            np.testing.assert_array_equal(controlled, predicted)
            self.assertEqual(predicted[5], grip)

    def test_isaac_lift_preserves_predicted_gripper(self):
        opened = np.r_[HOME, 1.5]
        closed = np.array([0., 1.34, .918, .886, .626, .51])
        lifted = np.array([0., 1.1844, .9884, .9823, .6491, .515])
        for q in (opened, closed, lifted):
            self.assertFalse(self.detector.ready(q, q))
        predicted = np.r_[lifted[:5], .5677]
        np.testing.assert_array_equal(self.detector.control_target(predicted), predicted.copy())
        self.assertEqual(predicted[5], .5677)

    def test_isaac_policy_controls_return_past_halfway(self):
        opened = np.r_[HOME, 1.5]
        closed = np.array([0., 1.34, .918, .886, .626, .51])
        for q in (opened, closed):
            self.detector.ready(q, q)
        for joint2 in (.26, .25, -.4):
            q = np.array([0., joint2, 1.46, 1.117, -.05, .56])
            self.assertFalse(self.detector.ready(q, q))
            expected = q.copy()
            np.testing.assert_array_equal(self.detector.control_target(q), expected)
        home = np.r_[HOME, .56]
        self.assertTrue(self.detector.ready(home, home))
        self.assertEqual(self.detector.hold_rad, .5)

    def test_hold_keeps_observed_arm_and_closing_target_under_contact(self):
        actual = np.r_[HOME, .66]
        actual[0] += .02
        last = np.r_[HOME, .60]
        node = Mock()
        stamp = 0
        sent = []
        events = []

        def snapshot():
            nonlocal stamp
            stamp += 40_000_000
            return None, actual.copy(), stamp
        node.snapshot.side_effect = snapshot
        node.command.side_effect = lambda q, t: sent.append(q.copy())
        result = self.ns['hold_returned_pose'](node, last, actual, 0, events.append, .5)
        np.testing.assert_allclose(result, np.r_[actual[:5], .5])
        self.assertGreaterEqual(stamp, 1_000_000_000)
        self.assertTrue(all(q[5] <= .60 for q in sent))
        self.assertFalse(events[0]['object_success_verified'])
        # Real contact can prevent measured r_joint from reaching .5; no failure.
        self.assertEqual(actual[5], .66)


if __name__ == '__main__':
    unittest.main()
