from copy import deepcopy
import ast
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from bringup_config import apply_motion_profile, validate


class RealSpeedProfileTests(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((ROOT / 'config/real.yaml').read_text(encoding='utf-8'))
        self.nav = yaml.safe_load(
            (ROOT.parent / 'jetrover_navigation/config/nav2_isaac.yaml').read_text(encoding='utf-8'))
        self.frontier = yaml.safe_load(
            (ROOT.parent / 'jetrover_navigation/config/frontier_ros2_isaac.yaml').read_text(encoding='utf-8'))

    def test_depth_does_not_delay_rgb_alignment(self):
        self.assertEqual(self.config['detector_depth']['depth_wait_wall_sec'],0.)
        self.assertTrue(self.config['detector_depth']['depth_use_grasp_roi'])
        approach = self.config['approach']
        self.assertEqual(approach['distance'], .296)
        self.assertEqual(approach['camera_depth_offset'], 0.)

    def test_real_nav_controller_smoother_and_behaviors_use_consistent_limits(self):
        validate(self.config)
        result = apply_motion_profile(self.nav, self.config, 'nav2')
        follow = result['controller_server']['ros__parameters']['FollowPath']
        smooth = result['velocity_smoother']['ros__parameters']
        self.assertEqual(follow['desired_linear_vel'], .12)
        self.assertEqual(follow['rotate_to_heading_angular_vel'], .55)
        self.assertEqual(follow['max_angular_accel'], 1.6)
        self.assertEqual(smooth['max_velocity'], [.14, 0., .55])
        self.assertEqual(smooth['min_velocity'], [0., 0., -.55])
        self.assertEqual(smooth['max_accel'], [.8, 0., 1.6])
        self.assertEqual(smooth['max_decel'], [-.8, 0., -1.6])
        self.assertLessEqual(follow['regulated_linear_scaling_min_speed'],
                             follow['desired_linear_vel'])
        self.assertEqual(result['behavior_server']['ros__parameters']['max_rotational_vel'], 1.0)

    def test_frontier_estimation_and_approach_fit_hardware_limits(self):
        result = apply_motion_profile(self.frontier, self.config, 'frontier')
        params = result['frontier_explorer']['ros__parameters']
        self.assertEqual(params['max_linear_speed_vmax'], .12)
        self.assertEqual(params['max_angular_speed_wmax'], .55)
        self.assertLessEqual(self.config['approach']['forward_speed'], .12)
        self.assertLessEqual(self.config['approach']['turn_speed'], .55)

    def test_real_approach_profile(self):
        approach = self.config['approach']
        self.assertEqual(approach['forward_speed'], .06)
        self.assertEqual(approach['turn_speed'], .16)
        self.assertEqual(approach['align_turn_speed'], .12)
        self.assertEqual(approach['velocity_mode'], 'direct')

    def test_isaac_profile_is_not_modified(self):
        before = deepcopy(self.nav)
        config = dict(self.config, environment='isaac')
        self.assertEqual(apply_motion_profile(self.nav, config, 'nav2'), before)

    def test_navigation_geometry_and_controller_behavior_are_not_changed(self):
        before = deepcopy(self.nav)
        result = apply_motion_profile(self.nav, self.config, 'nav2')
        for section in ('planner_server', 'local_costmap', 'global_costmap'):
            self.assertEqual(result[section], before[section])
        original = before['controller_server']['ros__parameters']['FollowPath']
        actual = result['controller_server']['ros__parameters']['FollowPath']
        for key in ('use_rotate_to_heading', 'allow_reversing', 'use_collision_detection', 'lookahead_dist'):
            self.assertEqual(actual[key], original[key])

    def test_invalid_limit_is_rejected_before_launch(self):
        self.config['motion']['linear_speed'] = float('nan')
        with self.assertRaises(ValueError):
            validate(self.config)

    def test_approach_velocity_modes(self):
        sys.path.insert(0, str(ROOT.parent / 'jetrover_vision/scripts'))
        from approach_velocity import ramp_velocity
        tree = ast.parse(
            (ROOT.parent / 'jetrover_vision/scripts/align_target.py').read_text(encoding='utf-8'))
        definition = next(n for n in tree.body if isinstance(
            n, ast.ClassDef) and n.name == 'SmoothPublisher')

        class Twist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.)
                self.angular = SimpleNamespace(z=0.)

        scope = dict(Twist=Twist, ramp_velocity=ramp_velocity, math=math)
        exec(compile(ast.Module(body=[definition], type_ignores=[]),
             '<SmoothPublisher>', 'exec'), scope)
        for mode, reference, expected in (
            ('direct', 'base', (.06, .16)),
            ('direct', 'camera', (.004, .012)),
            ('smooth', 'base', (.004, .06)),
        ):
            clock = SimpleNamespace(nanoseconds=0)
            node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: clock),
                                   create_timer=lambda *args: None)
            sent = []
            publisher = SimpleNamespace(
                publish=lambda msg: sent.append((msg.linear.x, msg.angular.z)))
            args = SimpleNamespace(velocity_mode=mode, distance_reference=reference,
                                   linear_accel=.2, angular_accel=3.)
            smooth = scope['SmoothPublisher'](node, publisher, args)
            msg = Twist()
            msg.linear.x, msg.angular.z = .06, .16
            smooth.publish(msg)
            clock.nanoseconds = 20000000
            smooth.tick()
            self.assertAlmostEqual(sent[-1][0], expected[0])
            self.assertAlmostEqual(sent[-1][1], expected[1])


if __name__ == '__main__':
    unittest.main()
