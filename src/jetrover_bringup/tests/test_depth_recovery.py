import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import unittest, json, time
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]


def method(path, name):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    node = next(n for c in tree.body if isinstance(c, ast.ClassDef)
                for n in c.body if isinstance(n, ast.FunctionDef) and n.name == name)
    env = dict(json=json, time=time, datetime=datetime, timezone=timezone)
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), env)
    return env[name]


class DepthRecoveryTests(unittest.TestCase):
    def test_visible_target_cannot_extend_missing_depth_deadline(self):
        path = ROOT.parent / 'jetrover_vision/scripts/align_target.py'
        check = method(path, 'depth_timed_out')
        node = NS(range_memory=True, wrist=None, last_depth_wall=None, args=NS(depth_timeout=5.))
        self.assertFalse(check(node, 14.9, 10.))
        self.assertTrue(check(node, 15., 10.))
        node.last_depth_wall = 14.
        self.assertFalse(check(node, 15., 10.))
        self.assertTrue(check(node, 19., 10.))
        node.wrist = object()
        self.assertFalse(check(node, 19., 10.))

    def test_depth_failure_keeps_exploring_until_fresh_range_returns(self):
        callback = method(ROOT / 'scripts/mission_manager.py', 'detection')
        node = Mock()
        node.require_depth_reacquire = True
        node.wait_since = None
        node.rgb_target_reason.return_value = 'ok'
        node.target_window.update.return_value = True
        node.target_counts = {}
        node.target_samples = []
        node.last_target_sample = 0.
        node.plan.state = 'EXPLORING'
        node.plan.collection = False
        for _ in range(10):
            callback(node, NS(data=json.dumps(dict(found=True, depth_valid=False))))
        node.apply.assert_not_called()
        self.assertTrue(node.require_depth_reacquire)
        callback(node, NS(data=json.dumps(dict(found=True, depth_valid=True))))
        self.assertFalse(node.require_depth_reacquire)
        node.apply.assert_called_once()


if __name__ == '__main__':
    unittest.main()
