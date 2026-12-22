from pathlib import Path
import sys
import unittest
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from place_plan import Path as Curve, segments
from place_client import audit, fit_bin_reach, FloorGuard


class PlacementTests(unittest.TestCase):
    def test_hardware_bin_release_uses_measured_front_and_servo_limits(self):
        from grasp_descent import fingertip
        from place_client import fit_real_bin
        from servo_mapping import model_to_pulse
        servo = yaml.safe_load((ROOT / 'config/servo_real.yaml').read_text(encoding='utf-8'))
        config = yaml.safe_load((ROOT / 'config/bin_drop_real.yaml').read_text(encoding='utf-8'))
        config['bin_drop'] = True
        actual = [-.02, -.82, 2.01, .955, .01, .57]
        for front in (.23, .245, .25):
            fit_real_bin(config, front)
            self.assertFalse(audit(config, actual, check_floor=False)['physical_release_tested'])
            plan = segments(config, actual)
            self.assertEqual(len(plan), 5)
            for i, (_, _, sample) in enumerate(plan):
                for u in np.linspace(0, 1, 61):
                    q = sample(u)
                    pulses = model_to_pulse(q, servo)
                    self.assertTrue(all(0 <= p <= 1000 for p in pulses))
                    if i < 2:
                        self.assertEqual(pulses[5], 540)
                    if i > 2:
                        self.assertEqual(pulses[5], 200)
                    if i in (1, 2, 3):
                        x, z, _ = fingertip(q)
                        self.assertAlmostEqual(x + config['shoulder_x_m'], front + .05, delta=.001)
                        self.assertGreater(z, config['rim_height_m'])
            self.assertAlmostEqual(fingertip(plan[2][2](0))[1], .17)
            np.testing.assert_allclose(plan[-1][2](1)[:5], config['travel_rad'])
        with self.assertRaises(ValueError):
            fit_real_bin(config, float('nan'))
        config['inset_m'] = .5
        with self.assertRaisesRegex(ValueError, 'outside arm reach'):
            fit_real_bin(config, .25)

    def test_bin_drop_without_base_retreat(self):
        for front in (.21412864, .23, .24, .25, .26, .27):
            config = yaml.safe_load((ROOT / 'config/bin_drop_isaac.yaml').read_text(encoding='utf-8'))
            config['bin_drop'] = True
            home = config['return_knots_rad'][-1]
            fit_bin_reach(config, front)
            report = audit(config, home + [.4])
            guard = FloorGuard()
            plan = segments(config, home + [.4])
            for i, heights in [(1, [.202, .145]), (3, [.145, .202])]:
                pads = np.array([guard.pad_center(plan[i][2](t)) for t in np.linspace(0, 1, 61)])
                np.testing.assert_allclose(pads[:, 0], front + .052, atol=.001)
                np.testing.assert_allclose(pads[[0, -1], 2], heights, atol=.0001)
            self.assertAlmostEqual(report['estimated_pad_center_m'][0], front + .052, delta=.002)
            self.assertGreater(report['minimum_rim_or_floor_clearance_m'], .001)
            np.testing.assert_allclose(config['return_knots_rad'][-1], home)

    def test_carry_only_never_opens_or_lowers_for_release(self):
        self.config['carry_only'] = True
        actual = np.r_[self.config['return_knots_rad'][-1], .53]
        actual[4] = .2
        plan = segments(self.config, actual)
        self.assertEqual(len(plan), 1)
        for u in np.linspace(0, 1, 101):
            self.assertEqual(plan[0][2](u)[5], .53)
        np.testing.assert_allclose(plan[0][2](1)[:5], self.config['return_knots_rad'][-1])
        audit(self.config, actual)

    def test_real_carry_preserves_grip_without_a_release_trajectory(self):
        real = yaml.safe_load((ROOT.parent / 'jetrover_bringup/config/real.yaml').read_text(encoding='utf-8'))
        config = dict(real['placement'], environment='real', carry_only=True)
        actual = np.array([0., -.7, 2., 1.18, 0., .54])
        plan = segments(config, actual)
        self.assertEqual(len(plan), 1)
        sample = plan[0][2]
        np.testing.assert_allclose(sample(0.), actual)
        np.testing.assert_allclose(sample(1.)[:5], config['home_rad'])
        for u in np.linspace(0., 1., 30):
            self.assertEqual(sample(u)[5], actual[5])

    def test_carry_floor_audit_from_each_calibrated_return_pose(self):
        self.config['carry_only'] = True
        for q in self.config['return_knots_rad']:
            self.assertGreaterEqual(
                audit(self.config, q + [.45])['minimum_floor_clearance_m'], .001)

    def test_retry_reset_does_not_lower_arm(self):
        self.setUp()
        self.config['reset_only'] = True
        actual = self.config['return_knots_rad'][-1] + [.5]
        plan = segments(self.config, actual)
        self.assertEqual(len(plan), 2)
        np.testing.assert_allclose(plan[-1][2](1), actual[:5] + [1.25])

    def setUp(self):
        self.config = yaml.safe_load((ROOT / 'config/placement.yaml').read_text(encoding='utf-8'))

    def test_curve_passes_through_knots_without_overshoot(self):
        knots = np.asarray(self.config['return_knots_rad'])
        curve = Curve(knots)
        for i, (a, b) in enumerate(zip(knots, knots[1:])):
            np.testing.assert_allclose(curve.sample(i / 6), a)
            for u in np.linspace(i / 6, (i + 1) / 6, 17):
                q = curve.sample(u)
                self.assertTrue(np.all(q >= np.minimum(a, b) - 1e-12))
                self.assertTrue(np.all(q <= np.maximum(a, b) + 1e-12))
        np.testing.assert_allclose(curve.sample(1.), knots[-1])

    def test_gripper_held_until_lowered_then_open_return(self):
        home = self.config['return_knots_rad'][-1]
        for held in (.45, .5):
            plan = segments(self.config, home + [held])
            previous = None
            for _, _, sample in plan:
                if previous is not None:
                    np.testing.assert_allclose(sample(0), previous)
                previous = sample(1)
            self.assertEqual(plan[1][2](1)[5], held)
            self.assertEqual(plan[2][2](1)[5], 1.25)
            for u in np.linspace(0, 1, 51):
                self.assertEqual(plan[-1][2](u)[5], 1.25)
            np.testing.assert_allclose(plan[-1][2](1)[:5], home)

    def test_isaac_bin_releases_over_rim_and_returns_to_driving_pose(self):
        config = yaml.safe_load((ROOT / 'config/bin_drop_isaac.yaml').read_text(encoding='utf-8'))
        config['bin_drop'] = True
        actual = [0., -.837, 2.0365, .955, 0., .5]
        report = audit(config, actual)
        self.assertGreater(report['minimum_rim_or_floor_clearance_m'], .001)
        np.testing.assert_allclose(report['estimated_pad_center_m'], [.302, 0., .145], atol=.002)
        self.assertAlmostEqual(report['estimated_pad_center_m'][0] - config['bin_distance'], .052, places=5)
        measured = [-.0006, -.7546, 2.0171, .949, .0017, .5]
        audit(config, measured)
        plan = segments(config, measured)
        self.assertEqual([duration for _, duration, _ in plan], [3., 1.2, 1., 1.2, 3.])
        np.testing.assert_allclose(plan[0][2](0), measured[:5] + [.5])
        self.assertEqual(plan[0][2](1)[5], .5)
        self.assertEqual(plan[1][2](0)[5], .5)
        self.assertEqual(plan[1][2](1)[5], .5)
        self.assertEqual(plan[2][2](1)[5], config['open_rad'])
        np.testing.assert_allclose(plan[-1][2](1), actual[:5] + [config['open_rad']])

    def test_nominal_floor_audit(self):
        report = audit(self.config)
        self.assertGreater(report['minimum_floor_clearance_m'], .004)
        self.assertFalse(report['physical_release_tested'])

    def test_off_home_alignment_is_continuous_slow_and_keeps_grip(self):
        actual = np.r_[self.config['return_knots_rad'][-1], .5]
        actual[4] = .4
        audit(self.config, actual)
        _, duration, sample = segments(self.config, actual)[0]
        np.testing.assert_allclose(sample(0), actual)
        np.testing.assert_allclose(sample(1)[:5], self.config['return_knots_rad'][-1])
        grid = np.array([sample(u) for u in np.linspace(0, 1, 501)])
        self.assertLessEqual(
            np.max(np.abs(np.diff(grid[:, :5], axis=0))) / (duration / 500), .25001)
        np.testing.assert_allclose(grid[:, 5], .5)

    def test_actual_pose_audit_rejects_invalid_start(self):
        actual = np.r_[self.config['return_knots_rad'][-1], .5]
        actual[2] = 3.
        with self.assertRaises(ValueError):
            audit(self.config, actual)


if __name__ == '__main__':
    unittest.main()
