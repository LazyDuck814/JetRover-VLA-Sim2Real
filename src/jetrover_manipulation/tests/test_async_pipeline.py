"""Exercise the real client loop with a slow fake policy and fake ROS feedback."""
import argparse
import ast
from concurrent.futures import Future
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / 'scripts/grasp_client.py'


class PipelineTests(unittest.TestCase):
    def test_next_prediction_starts_from_measured_pose_after_execution(self):
        self.run_pipeline(False)

    def test_prefetch_overlaps_commands_and_skips_only_executed_targets(self):
        self.run_pipeline(True)

    def test_prefetch_from_before_feedback_recovery_is_discarded(self):
        self.run_pipeline(True, recover=True)

    def run_pipeline(self, asynchronous, recover=False):
        commands = []
        observations = []
        overlaps = []
        home = np.array([0., -.837, 2.0365, 1.1917, 0.])

        class FakeBridge:
            def __init__(self, args):
                self.ros_joint_names = args.joint_names
                self.recovery_id = 0
                self.q = np.r_[home, 1.5]
                self.q[0] = .04
                self.pub = SimpleNamespace(get_subscription_count=lambda: 1)

            def snapshot(self):
                if recover and self.recovery_id == 0 and len(commands) >= 9:
                    self.recovery_id += 1
                return np.zeros((2, 2, 3), dtype=np.uint8), self.q.copy(), time.monotonic_ns()

            def command(self, q, stamp):
                self.q = q.copy()
                commands.append((stamp, q.copy()))

            def destroy_node(self): pass

        def predict(args, image_dir, iteration, rgb, q):
            before = len(commands)
            observations.append((before, q.copy()))
            time.sleep(.12)
            if iteration:
                overlaps.append(len(commands) > before)
            actions = np.tile(q, (50, 1))
            actions[:, 0] += .005
            actions[:, 4] = np.deg2rad(8.)
            return actions, image_dir / 'fake.png', .12
        names = {'parse_arguments', 'main', 'ReturnHold', 'limit_target', 'Prefetch'}
        tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
        nodes = [n for n in tree.body if isinstance(
            n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
        ns = dict(argparse=argparse, Future=Future, Path=Path, np=np, time=time, threading=threading, json=json,
                  datetime=datetime, timezone=timezone,
                  HOME=home, JOINTS=['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint'],
                  GRIP_HOLD_RAD=.5, GRIPPER_MAX=1.5,
                  REAL_JOINT1_RAD=np.deg2rad(-1.2),
                  MAX_TARGET_SPEED=np.array([.5, 1.3, .9, .7, .7, 1.5]), INSTRUCTION='pick',
                  Bridge=FakeBridge, PreGraspAdjust=lambda: None, predict=predict,
                  wait_for_arm_subscriber=lambda _: None,
                  rclpy=SimpleNamespace(init=lambda: None, spin=lambda _: None, shutdown=lambda: None))
        ns['wait_for_policy'] = lambda *args: dict(model='smolvla', joint_names=ns['JOINTS'],
                                                   action_shape=[50, 6], fps=30, checkpoint='fake')
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), 'exec'), ns)
        with tempfile.TemporaryDirectory(dir=SOURCE.parents[1]) as folder:
            argv = ['grasp_client', '--environment', 'real', '--execute', '--seconds', '.95',
                    '--chunk-steps', '10', '--output', folder, *(['--async'] if asynchronous else [])]
            with patch('sys.argv', argv):
                ns['main']()
            time.sleep(.15)
            path = next(Path(folder).glob('trial_*.jsonl'))
            events = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
            predictions = [row for row in events if row['event'] == 'prediction']
        if recover:
            self.assertTrue(any(row.get('reason') == 'prefetch_invalidated' for row in events))
            self.assertEqual([row['iteration'] for row in predictions[:2]], [0, 2])
            self.assertEqual(predictions[1]['first_action_index'], 0)
            return
        self.assertGreaterEqual(len(observations), 2)
        self.assertEqual(any(overlaps), asynchronous)
        count, observed = observations[1]
        self.assertGreaterEqual(count, 8)
        if not asynchronous:
            self.assertEqual(count, 10)
        self.assertEqual(predictions[1]['first_action_index'], 2 if asynchronous else 0)
        np.testing.assert_array_equal(observed, commands[7 if asynchronous else 9][1])
        self.assertGreater(len(commands), 10)
        self.assertAlmostEqual(commands[-1][1][0], np.deg2rad(-1.2))
        self.assertTrue(all(q[4] == 0. for _, q in commands))
        for (_, a), (_, b) in zip(commands[:-1], commands[1:]):
            self.assertLessEqual(abs(b[0] - a[0]), .5 * .05 + 1e-8)


if __name__ == '__main__':
    unittest.main()
