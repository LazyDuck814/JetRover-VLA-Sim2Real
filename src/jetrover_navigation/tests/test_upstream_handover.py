"""Run real bridge handover methods without requiring local ROS imports."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import time
import unittest

path = Path(__file__).resolve().parents[1] / 'scripts/frontier_bridge.py'
original = next(n for n in ast.parse(path.read_text(
    encoding='utf-8')).body if isinstance(n, ast.ClassDef))
methods = [m for m in original.body if isinstance(m, ast.FunctionDef) and m.name in (
    'tick', 'control_reply', 'stop_cb', 'finished', 'landmark_cb', 'accepted', 'goal_failure', 'publish_speed_limit')]
cls = ast.ClassDef(name='Bridge', bases=[], keywords=[], body=methods, decorator_list=[])
constants = SimpleNamespace(ACTION_START=1, ACTION_STOP=2, STATE_IDLE=0, STATE_RUNNING=1)
scope = {'time': time, 'math': math, 'yaw': lambda _: 0., 'SpeedLimit': SimpleNamespace,
         'ControlExploration': SimpleNamespace(Request=constants)}
exec(compile(ast.fix_missing_locations(ast.Module(
    body=[cls], type_ignores=[])), str(path), 'exec'), scope)


class HandoverTests(unittest.TestCase):
    def test_isaac_keeps_active_goal_after_120_seconds(self):
        n = self.node()
        n.now = lambda: 180.
        n.started = 0.
        n.goal_handle = object()
        n.get_parameter = lambda name: SimpleNamespace(value=True)
        n.tick()
        self.assertEqual(n.events, [])

    def test_stop_after_home_publishes_new_idle(self):
        n = self.node()
        n.last_report = 'HOME_REACHED'
        n.home = (0, 0, 0)
        n.cancel_own = lambda: None
        n.stop_cb(None, SimpleNamespace())
        n.external_idle = True
        n.tick()
        self.assertIn(('state', 'IDLE'), n.events)

    def test_home_timeout_reports_failure_after_cancel(self):
        n = self.node()
        n.goal_kind = 'HOME'
        n.canceling = True
        n.goal_timed_out = True
        n.finished(SimpleNamespace(result=lambda: SimpleNamespace(status=5)))
        self.assertIn(('state', 'HOME_FAILED'), n.events)
        self.assertEqual(n.mode, 'IDLE')

    def node(self):
        n = scope['Bridge']()
        n.last_clock = 0.
        n.now = lambda: 1.
        n.reset = False
        n.control_future = None
        n.control_started = time.monotonic()
        n.pending = False
        n.goal_handle = None
        n.control = SimpleNamespace(service_is_ready=lambda: True)
        n.nav = SimpleNamespace(server_is_ready=lambda: True)
        n.mode = 'RETURN'
        n.external_idle = False
        n.external_running = False
        n.speed_limit_pub = None
        n.events = []
        n.command = lambda a: n.events.append(('control', a))
        n.report = lambda s: n.events.append(('state', s))
        n.send = lambda k: n.events.append(('send', k))
        return n

    def test_speed_limit_is_restored_before_return_goal_is_sent(self):
        n = self.node()
        n.p = {'exploration_speed_mps': .42}
        n.speed_limit_pub = SimpleNamespace(publish=lambda msg: n.events.append(('speed', msg.speed_limit)))
        n.mode = 'EXPLORE'
        n.publish_speed_limit()
        n.mode = 'RETURN'
        n.external_idle = True
        n.tick()
        self.assertEqual(n.events[:3], [('speed', .42), ('speed', 0.), ('send', 'HOME')])

    def test_home_waits_for_external_idle(self):
        n = self.node()
        n.tick()
        self.assertIn(('control', 2), n.events)
        self.assertNotIn(('send', 'HOME'), n.events)

    def test_stopping_ack_is_not_idle(self):
        n = self.node()
        n.control_reply(SimpleNamespace(result=lambda: SimpleNamespace(accepted=True, state=4)))
        n.tick()
        self.assertFalse(n.external_idle)
        self.assertNotIn(('send', 'HOME'), n.events)

    def test_idle_ack_allows_home(self):
        n = self.node()
        n.control_reply(SimpleNamespace(result=lambda: SimpleNamespace(accepted=True, state=0)))
        n.tick()
        self.assertIn(('send', 'HOME'), n.events)

    def test_service_future_prevents_home(self):
        n = self.node()
        n.control_future = object()
        n.external_idle = True
        n.tick()
        self.assertNotIn(('send', 'HOME'), n.events)

    def test_landmark_waits_for_frontier_idle_and_reports_matching_id(self):
        n = self.node()
        n.mode, n.landmark_id, n.p = 'IDLE', None, {'map_frame': 'map'}
        goal = SimpleNamespace(header=SimpleNamespace(frame_id='map', stamp=SimpleNamespace(sec=2, nanosec=10)),
                               pose=SimpleNamespace(position=SimpleNamespace(x=1., y=2.),
                                                    orientation=SimpleNamespace(z=0., w=1.)))
        n.landmark_cb(goal)
        n.tick()
        self.assertIn(('control', 2), n.events)
        n.external_idle = True
        n.tick()
        self.assertIn(('send', 'LANDMARK'), n.events)
        self.assertIn(('state', 'LANDMARK_ACTIVE 2000000010'), n.events)
        n.goal_kind, n.canceling, n.goal_timed_out = 'LANDMARK', False, False
        n.finished(SimpleNamespace(result=lambda: SimpleNamespace(status=4)))
        self.assertIn(('state', 'LANDMARK_REACHED 2000000010'), n.events)
        self.assertEqual(n.mode, 'IDLE')

    def test_superseded_landmark_failure_does_not_replace_idle(self):
        n = self.node()
        n.goal_kind, n.mode = 'LANDMARK', 'IDLE'
        n.goal_failure('GOAL_REJECTED')
        self.assertEqual(n.events, [])

    def test_landmark_request_exception_reports_matching_failure(self):
        def fail():
            raise RuntimeError('Nav2 unavailable')

        n = self.node()
        n.mode, n.goal_kind, n.landmark_id = 'LANDMARK', 'LANDMARK', 42
        n.get_logger = lambda: SimpleNamespace(error=lambda _: None)
        n.accepted(SimpleNamespace(result=fail))
        self.assertEqual(n.events, [('state', 'LANDMARK_FAILED 42')])
        self.assertEqual(n.mode, 'IDLE')


if __name__ == '__main__':
    unittest.main()
