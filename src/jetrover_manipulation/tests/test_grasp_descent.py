import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from grasp_descent import VerticalDescent, fingertip
from servo_mapping import TICK_RAD


class VerticalDescentTests(unittest.TestCase):
    def test_vertical_descent_reduces_inward_motion_and_keeps_target_height(self):
        actual = np.array([-.0212, 1.2576, .8518, 1.0377, .1212, .8682])
        target = np.array([-.0212, 1.35, .90, math.pi - 2.25 - .001, .1313, 1.0381])
        corrected = VerticalDescent().correct(target, actual, actual)
        self.assertGreater(fingertip(actual)[0] - fingertip(target)[0], .006)
        self.assertGreater(fingertip(corrected)[0] - fingertip(target)[0], .003)
        self.assertLessEqual(fingertip(corrected)[0], fingertip(actual)[0])
        self.assertLessEqual(np.max(np.abs(corrected[1:4] - target[1:4])), .12)
        np.testing.assert_allclose(fingertip(corrected)[1:], fingertip(target)[1:])
        np.testing.assert_array_equal(corrected[[0, 4, 5]], target[[0, 4, 5]])

    def test_inward_tilt_uses_only_the_wrist_to_restore_vertical(self):
        actual = np.array([-.0212, 1.2576, .8518, 1.0377, .1212, 1.5])
        target = np.array([-.0212, 1.2921, .847, 1.07, .1313, 1.4])
        corrected = VerticalDescent().correct(target, actual, actual)
        self.assertAlmostEqual(fingertip(corrected)[2], math.pi)
        self.assertGreater(fingertip(corrected)[0], fingertip(target)[0])
        np.testing.assert_array_equal(corrected[[0, 1, 2, 4, 5]], target[[0, 1, 2, 4, 5]])

    def test_inward_tilt_still_corrects_measured_forward_error(self):
        actual = np.array([0., 1.35, .90, math.pi - 2.25, .12, 1.5])
        last = np.array([0., 1.20, .85, 1.09, .12, 1.5])
        target = np.array([0., 1.33, .88, 1.00, .12, 1.4])
        wrist_only = target.copy()
        wrist_only[3] = math.pi - sum(target[1:3])
        corrected = VerticalDescent().correct(target, actual, last)
        extra = fingertip(corrected)[0] - fingertip(wrist_only)[0]
        self.assertGreater(extra, .001)
        self.assertLessEqual(extra, .008000001)
        np.testing.assert_allclose(fingertip(corrected)[1:], fingertip(wrist_only)[1:])
        np.testing.assert_array_equal(corrected[[0, 4, 5]], target[[0, 4, 5]])

    def test_lift_passes_through_unmodified(self):
        low = np.array([-.0212, 1.2921, .847, 1.0515, .1313, 1.0381])
        lift = np.array([-.016, 1.2576, .8518, 1.0377, .1212, .8682])
        np.testing.assert_array_equal(VerticalDescent().correct(lift, low, low), lift)

    def test_corrects_measured_inward_lag_with_an_outward_policy_target(self):
        actual = np.array([0., 1.30, .85, math.pi - 2.15 - .001, .12, 1.5])
        last = np.array([0., 1.20, .85, 1.09, .12, 1.5])
        target = np.array([0., 1.25, .85, 1.04, .12, 1.5])
        actual_x = fingertip(actual)[0]
        target_x = fingertip(target)[0]
        self.assertGreater(target_x, actual_x)
        descent = VerticalDescent()
        corrected = descent.correct(target, actual, last)
        offset = fingertip(corrected)[0] - target_x
        self.assertGreater(offset, .001)
        self.assertLessEqual(offset, .008000001)
        np.testing.assert_allclose(fingertip(corrected)[1:], fingertip(target)[1:])
        np.testing.assert_array_equal(corrected[[0, 4, 5]], target[[0, 4, 5]])
        np.testing.assert_array_equal(descent.correct(target, actual, last), corrected)

    def test_logged_inward_pitch_and_base_error_use_measured_feedback(self):
        target = np.deg2rad([-1.2, 74.45, 43.83, 63.09, 7.27, 80.])
        last = np.deg2rad([-1.2, 74.45, 43.83, 61.72, 7.27, 80.])
        actual = np.deg2rad([-.96, 79.68, 45.36, 62.16, 7.44, 80.])
        descent = VerticalDescent()
        corrected = descent.correct(target, actual, last)
        self.assertAlmostEqual(corrected[0], target[0] - TICK_RAD)
        self.assertLess(fingertip(corrected)[2], math.pi)
        self.assertLess(corrected[1], target[1])
        self.assertLess(corrected[2], target[2])
        self.assertLessEqual(np.max(np.abs(corrected[1:4] - target[1:4])), .120000001)
        np.testing.assert_array_equal(corrected[4:], target[4:])
