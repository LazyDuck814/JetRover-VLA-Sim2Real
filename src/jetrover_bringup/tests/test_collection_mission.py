import ast
import json
import math
import queue
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from mission_core import Mission, TargetWindow, VelocitySelection, landmark_goal
from bringup_config import parse_collection_objects


class CollectionTests(unittest.TestCase):
    def test_sim_gate_forwards_short_steering_correction_between_heartbeats(self):
        tree = ast.parse((SCRIPTS / 'velocity_gate.py').read_text(encoding='utf-8'))
        gate = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        scope = dict(Node=object, time=time)
        exec(compile(ast.Module(body=[gate], type_ignores=[]), 'velocity_gate', 'exec'), scope)
        node = object.__new__(scope['Gate'])
        node.sim = True
        node.selection = VelocitySelection(2.)
        node.selection.select('approach', time.monotonic())
        sent = []
        node.tick = lambda: sent.append(node.selection.output(time.monotonic()))
        node.receive('navigation', (0., 1.))
        for command in [(.3, 0.), (.3, .2), (.3, .2), (.3, 0.), (0., 0.)]:
            node.receive('approach', command)
        self.assertEqual(sent, [(.3, 0.), (.3, .2), (.3, 0.), (0., 0.)])

    def manager(self):
        tree = ast.parse((SCRIPTS / 'mission_manager.py').read_text(encoding='utf-8'))
        original = next(node for node in tree.body if isinstance(node, ast.ClassDef))
        names = {'collection_observation', 'collection_candidates', 'select_collection_target', 'nav',
                 'detection', 'fresh_collection_target', 'defer_object',
                 'object_observation', 'bin_observation', 'visible_candidate',
                 'finish_stage_process', 'defer_approach', 'drain',
                 'check_stage_deadline', 'update_readiness'}
        methods = [node for node in original.body if isinstance(node, ast.FunctionDef) and node.name in names]
        manager = ast.ClassDef(name='Manager', bases=[], keywords=[], body=methods, decorator_list=[])
        scope = dict(json=json, time=time, math=math, queue=queue, Mission=Mission, OBJECT_NAMES={'greenblock', 'blacklego'},
                     String=lambda **fields: SimpleNamespace(**fields))
        exec(compile(ast.fix_missing_locations(ast.Module(body=[manager], type_ignores=[])), '<collection>', 'exec'), scope)
        node = scope['Manager']()
        node.plan = Mission(collection=True, requested_objects=('blacklego', 'greenblock'))
        node.plan.state = 'EXPLORING'
        node.config = dict(environment='isaac', frames={'map': 'map'}, trashbox_class='trashbox')
        node.bin_target = node.object_target = None
        node.bin_window_entered = False
        node.object_window_entered = False
        node.wait_since, node.unavailable = None, {}
        node.grasp_deadline_ns = None
        node.collection_received = None
        node.drain = lambda: None
        node.target_window = TargetWindow(.10, 0., 1, .10)
        node.bin_window = TargetWindow(.03, 0., 1, .03)
        node.effects = []
        node.align_status = SimpleNamespace(publish=lambda _: None)
        node.apply = node.effects.extend
        node.report = lambda *_: None
        node.robot_map_xy = lambda: (0., 0.)
        return node

    @staticmethod
    def observe(node, *landmarks, visible=None):
        observations = [] if visible is None else [dict(landmark_id=visible, width=640, height=480,
            depth_valid=True, base_valid=True, target_xyz_camera=[0., 0., .6],
            box=[280, 200, 320, 240], stamp=dict(sec=1, nanosec=0), found=True, stale=False, age_sec=.05)]
        node.collection_observation(SimpleNamespace(data=json.dumps(dict(
            frame='map', landmarks=landmarks, observations=observations))))

    def test_intermittent_bin_visibility_never_restarts_frontier(self):
        node = self.manager()
        for confirmed in (False, True):
            records = [dict(id=1, label='trashbox')] if confirmed else []
            for sec, visible in enumerate((True, False, True, False, True), 1):
                frame = dict(trashbox_visible=visible, stale=False, stamp=dict(sec=sec, nanosec=0))
                node.detection(SimpleNamespace(data=json.dumps(frame)))
                self.observe(node, *records)
                self.assertEqual(node.plan.bin_ready, confirmed)
                self.assertEqual(node.plan.state, 'EXPLORING')
                self.assertEqual(node.effects, [])

    def test_confirmed_bin_does_not_interrupt_exploration_until_object_is_visible(self):
        node = self.manager()
        bin_record = dict(id=1, label='trashbox')
        green = dict(id=2, label='greenblock')
        self.observe(node, bin_record)
        self.assertTrue(node.plan.bin_ready)
        self.assertEqual(node.effects, [])
        self.assertEqual(node.plan.state, 'EXPLORING')
        self.observe(node, bin_record, green, visible=2)
        self.assertEqual(node.effects, ['hold', 'kill_child', 'stop_navigation'])
        self.assertEqual(node.plan.stop_purpose, 'approach')
        self.assertEqual(node.plan.active_object, 'greenblock')

    def test_object_is_mapped_before_bin_without_starting_pickup(self):
        for visible in (1, None):
            with self.subTest(visible=visible):
                node = self.manager()
                obj = dict(id=1, label='greenblock')
                bin_record = dict(id=2, label='trashbox')
                self.observe(node, obj, visible=1)
                self.assertEqual(node.effects, [])
                self.assertEqual(node.plan.state, 'EXPLORING')
                self.observe(node, obj, bin_record, visible=visible)
                if visible is None:
                    self.assertEqual(node.effects, [])
                    self.assertEqual(node.plan.state, 'EXPLORING')
                    self.observe(node, obj, bin_record, visible=1)
                self.assertEqual(node.effects, ['hold', 'kill_child', 'stop_navigation'])
                self.assertEqual(node.plan.stop_purpose, 'approach')
                self.assertEqual(node.object_target['label'], 'greenblock')

    def test_frontier_never_diverts_to_another_landmark_while_box_is_visible(self):
        node = self.manager()
        black = dict(id=1, label='blacklego', position=[4., 1., 0.])
        green = dict(id=2, label='greenblock', position=[3., 1., 0.])
        bin_record = dict(id=3, label='trashbox')
        node.robot_map_xy = lambda: (2., 1.)
        self.observe(node, black, green)
        self.assertEqual(node.effects, [])
        for left in (1, 40, 63, 64):
            target = dict(class_name='blacklego', landmark_id=1, found=True, stale=False, age_sec=.01,
                          width=640, height=360, box=[left, 60, left+30, 100], stamp=dict(sec=1, nanosec=0),
                          depth_valid=True, base_valid=True, target_xyz_camera=[0., 0., .75])
            node.collection_observation(SimpleNamespace(data=json.dumps(dict(
                frame='map', landmarks=[black, green, bin_record], observations=[target], visible=[target]))))
            if left < 64:
                self.assertEqual(node.effects, [])
                self.assertEqual(node.plan.state, 'EXPLORING')
        self.assertEqual(node.object_target, black)
        self.assertEqual(node.plan.stop_purpose, 'approach')

    def test_visible_target_is_preferred_over_a_closer_mapped_object(self):
        node = self.manager()
        black = dict(id=1, label='blacklego', position=[4., 1., 0.])
        green = dict(id=2, label='greenblock', position=[3., 1., 0.])
        self.observe(node, black, green, dict(id=3, label='trashbox'), visible=1)
        self.assertEqual(node.object_target, black)
        self.assertEqual(node.plan.stop_purpose, 'approach')

    def test_unreachable_object_allows_other_mapped_object_before_exploration(self):
        node = self.manager()
        node.plan.state = 'WAIT_READY'
        node.plan.completed_picks = 1
        black = dict(id=1, label='blacklego', position=[4., 1., 0.])
        green = dict(id=2, label='greenblock', position=[3., 1., 0.])
        self.observe(node, black, green, dict(id=3, label='trashbox'))
        self.assertTrue(node.select_collection_target())
        self.assertEqual(node.object_target, green)
        node.plan.state = 'NAVIGATING_OBJECT'
        node.defer_object()
        self.assertEqual(node.plan.landmark_result(False), ['hold'])
        self.assertTrue(node.select_collection_target())
        self.assertEqual(node.object_target, black)

    def test_slow_sim_does_not_defer_redblock_after_120_wall_seconds(self):
        node = self.manager()
        node.config['timeouts'] = {'approach': 120.}
        node.plan.state = 'APPROACHING'
        node.plan.active_object = 'redblock'
        node.child_marker = False
        node.entered = 0.
        for elapsed in (120.1, 700., 3600.):
            node.last_clock = int(elapsed * 1e9)
            node.check_stage_deadline(elapsed)
            self.assertEqual(node.plan.state, 'APPROACHING')
            self.assertEqual(node.effects, [])
        self.assertEqual(node.plan.child_exit('approach', 0, True), ['hold', 'spawn_grasp'])

    def test_isaac_explores_while_policy_loads(self):
        node = self.manager()
        node.config['timeouts'] = {'startup': 240., 'detector': 15.}
        node.entered = node.target_time = node.collection_received = 10.
        node.home = True
        node.server_ready = False
        node.health_future = SimpleNamespace(done=lambda: False)
        node.last_ready_missing = []
        node.plan.state = 'WAIT_READY'
        node.config['environment'] = 'real'
        node.update_readiness(10.)
        self.assertEqual(node.effects, [])
        node.config['environment'] = 'isaac'
        node.update_readiness(10.)
        self.assertIn('start_navigation', node.effects)
        node.effects.clear()
        node.plan.state = 'WAIT_POLICY'
        node.update_readiness(3600.)
        self.assertEqual(node.effects, [])
        node.health_future = SimpleNamespace(done=lambda: True, result=lambda: True)
        node.update_readiness(3601.)
        self.assertEqual(node.effects, ['hold', 'spawn_grasp'])

    def test_wait_ready_does_not_restart_frontier_during_mapped_target_cooldown(self):
        node = self.manager()
        node.config['timeouts'] = {'startup': 240., 'detector': 15.}
        node.plan.state = 'WAIT_READY'
        node.plan.completed_picks = 1
        node.plan.bin_ready = node.server_ready = node.home = True
        node.last_ready_missing = []
        node.entered = node.collection_received = node.target_time = time.monotonic()
        node.collection_landmarks = [dict(id=2, label='greenblock')]
        node.collection_visible = {}
        node.unavailable['greenblock'] = node.entered + 4.
        node.update_readiness(node.entered)
        self.assertEqual(node.effects, [])
        node.unavailable.clear()
        node.update_readiness(node.entered)
        self.assertEqual(node.plan.stop_purpose, 'object')
        self.assertNotIn('start_navigation', node.effects)

    def test_temporary_detection_loss_preserves_the_active_approach(self):
        node = self.manager()
        node.plan.state = 'APPROACHING'
        node.plan.active_object = 'greenblock'
        node.object_target = dict(id=4, label='greenblock')
        statuses = []
        node.align_status.publish = lambda msg: statuses.append(json.loads(msg.data))

        for visible in (4, None, 4):
            self.observe(node, node.object_target, visible=visible)

        self.assertEqual([status['found'] for status in statuses], [True, False, True])
        self.assertEqual(node.plan.state, 'APPROACHING')
        self.assertEqual(node.effects, [])
        self.assertEqual(node.plan.child_exit('approach', 0, True), ['hold', 'spawn_grasp'])

    def test_depth_track_only_for_active_object(self):
        node = self.manager()
        node.plan.state = 'APPROACHING'
        node.object_target = dict(id=4, label='greenblock')
        statuses = []
        node.align_status.publish = lambda msg: statuses.append(json.loads(msg.data))
        for key in [7, 4]:
            view = dict(class_name='greenblock', landmark_id=key, source='depth_track',
                        found=True, depth_valid=True, stale=False)
            node.collection_observation(SimpleNamespace(data=json.dumps(dict(
                frame='map', landmarks=[node.object_target], observations=[], depth_tracks=[view], stale=False))))
        self.assertFalse(statuses[0]['found'])
        self.assertEqual(statuses[1]['source'], 'depth_track')
        self.assertEqual(node.collection_visible, {})

    def test_completed_child_routes_target_loss_or_grasp_once(self):
        for marker in (False, True):
            with self.subTest(marker=marker):
                node = self.manager()
                node.plan.state = 'APPROACHING'
                node.plan.active_object = 'greenblock'
                node.object_target = dict(id=4, label='greenblock')
                node.child_kind = 'approach'
                node.child_marker = marker
                node.approach_loss = 'Target absent for timeout.'
                node.child = SimpleNamespace(poll=lambda: 0, returncode=0,
                                             stdout=SimpleNamespace(close=lambda: None))
                node.child_thread = SimpleNamespace(is_alive=lambda: False)
                self.assertTrue(node.finish_stage_process())
                self.assertFalse(node.finish_stage_process())
                if marker:
                    self.assertEqual(node.plan.state, 'GRASPING')
                    self.assertEqual(node.effects, ['hold', 'spawn_grasp'])
                else:
                    self.assertEqual(node.plan.state, 'STARTING_EXPLORATION')
                    self.assertEqual(node.effects, ['hold', 'kill_child', 'start_navigation'])
                    self.assertIsNone(node.object_target)
                    self.assertGreater(node.unavailable['greenblock'], time.monotonic())
                    self.assertNotIn('blacklego', node.unavailable)

    def test_live_target_interrupts_frontier_but_never_nav2_landmark_travel(self):
        for state in ('EXPLORING', 'NAVIGATING_OBJECT'):
            with self.subTest(state=state):
                node = self.manager()
                node.plan.state = state
                node.plan.bin_ready = True
                if state == 'NAVIGATING_OBJECT':
                    node.plan.active_object = 'greenblock'
                    node.object_target = dict(id=2, label='greenblock')
                target = dict(class_name='greenblock', found=True, stale=False, depth_valid=False,
                              age_sec=.05, width=640, height=360, box=[110, 150, 140, 180],
                              stamp=dict(sec=1, nanosec=0))
                message = SimpleNamespace(data=json.dumps(dict(frame='map', landmarks=[],
                                                               observations=[], visible=[target])))
                node.collection_observation(message)
                self.assertEqual(node.effects, [])
                target.update(depth_valid=True, base_valid=True, target_xyz_camera=[0., 0., .6])
                message = SimpleNamespace(data=json.dumps(dict(frame='map', landmarks=[],
                                                               observations=[], visible=[target])))
                node.collection_observation(message)
                if state == 'NAVIGATING_OBJECT':
                    node.landmark_request = 42
                    node.nav_text = 'LANDMARK_ACTIVE 42'
                    node.collection_observation(message)
                    self.assertEqual(node.plan.target(True, label='greenblock'), [])
                    node.nav(SimpleNamespace(data='LANDMARK_REACHED 41'))
                    self.assertEqual(node.effects, [])
                    self.assertEqual(node.plan.state, 'NAVIGATING_OBJECT')
                    self.assertEqual(node.collection_visible['greenblock'], target)
                    node.nav(SimpleNamespace(data='LANDMARK_REACHED 42'))
                    self.assertEqual(node.effects, ['approach_velocity', 'spawn_approach'])
                else:
                    self.assertEqual(node.effects, ['hold', 'kill_child', 'stop_navigation'])
                    self.assertEqual(node.plan.stop_purpose, 'approach')
                    self.assertEqual(node.plan.navigation('IDLE'), [])
                    self.assertEqual(node.plan.service('stop_navigation', True), [])
                    self.assertEqual(node.plan.navigation('IDLE'), ['approach_velocity', 'spawn_approach'])
                published = []
                node.align_status = SimpleNamespace(publish=lambda msg: published.append(json.loads(msg.data)))
                node.collection_observation(message)
                self.assertEqual(published, [target])

    def test_edge_or_invalid_depth_cannot_trigger_mapped_navigation(self):
        node = self.manager()
        records = [dict(id=1, label='trashbox'), dict(id=2, label='greenblock')]
        for box, depth in [([63, 100, 90, 150], True), ([540, 100, 577, 150], True),
                           ([300, 35, 330, 70], True), ([300, 300, 330, 360], True),
                           ([300, 140, 330, 180], False), ([64, 36, 90, 70], True)]:
            target = dict(landmark_id=2, found=True, stale=False, age_sec=.01, width=640, height=360,
                          box=box, stamp=dict(sec=1, nanosec=0), depth_valid=depth,
                          base_valid=depth, target_xyz_camera=[0., 0., .6])
            node.collection_observation(SimpleNamespace(data=json.dumps(dict(
                frame='map', landmarks=records, observations=[target]))))
            if box != [64, 36, 90, 70]:
                self.assertEqual(node.effects, [])
        self.assertEqual(node.plan.stop_purpose, 'approach')

    def test_blacklego_from_frontier_then_yellowlego_by_nav2(self):
        node = self.manager()
        plan = node.plan = Mission(execute=True, collection=True, travel_pose=True, bin_drop_ready=True,
                                   requested_objects=('blacklego', 'yellowlego'))
        records = [dict(id=1, label='trashbox'), dict(id=2, label='blacklego'),
                   dict(id=3, label='yellowlego')]
        self.assertIn('spawn_approach_pose', plan.ready())
        plan.child_exit('approach_pose', 0, True)
        plan.ready()
        plan.service('start_navigation', True)
        self.observe(node, *records)
        self.assertEqual(plan.state, 'EXPLORING')
        self.observe(node, *records, visible=2)
        self.assertEqual(plan.active_object, 'blacklego')
        plan.service('stop_navigation', True)
        self.assertEqual(plan.navigation('IDLE'), ['approach_velocity', 'spawn_approach'])
        for pick in (1, 2):
            self.assertIn('spawn_grasp', plan.child_exit('approach', 0, True))
            self.assertIn('spawn_carry_pose', plan.child_exit('grasp', 0, True))
            self.assertIn('navigate_landmark', plan.child_exit('carry_pose', 0, True))
            self.observe(node, *records, visible=3)
            self.assertEqual(plan.state, 'NAVIGATING_BIN')
            self.assertIn('spawn_bin_approach', plan.landmark_result(True))
            self.assertIn('spawn_bin_drop', plan.child_exit('bin_approach', 0, True))
            effects = plan.child_exit('bin_drop', 0, True)
            if pick == 2:
                self.assertIn('return_home', effects)
                break
            self.assertIn('spawn_approach_pose', effects)
            plan.child_exit('approach_pose', 0, True)
            self.assertTrue(node.select_collection_target())
            self.assertEqual(plan.active_object, 'yellowlego')
            plan.service('stop_navigation', True)
            self.assertIn('navigate_landmark', plan.navigation('IDLE'))
            node.landmark_request = 42
            node.nav_text = 'LANDMARK_ACTIVE 42'
            node.effects.clear()
            for _ in range(5):
                self.observe(node, *records, visible=3)
            self.assertEqual(plan.state, 'NAVIGATING_OBJECT')
            self.assertEqual(node.effects, [])
            node.nav(SimpleNamespace(data='LANDMARK_REACHED 42'))
            self.assertEqual(node.effects, ['approach_velocity', 'spawn_approach'])

    def test_second_object_first_seen_during_resumed_exploration_uses_camera(self):
        node = self.manager()
        plan = node.plan
        bin_record = dict(id=1, label='trashbox')
        first = dict(id=2, label='blacklego')
        second = dict(id=3, label='greenblock')
        self.observe(node, bin_record, first, visible=2)
        plan.state = 'DROPPING_IN_BIN'
        plan.child_exit('bin_drop', 0, True)
        self.assertFalse(node.select_collection_target())
        plan.ready()
        plan.service('start_navigation', True)
        self.assertEqual(plan.state, 'EXPLORING')
        self.observe(node, bin_record, first, second)
        self.assertEqual(plan.state, 'EXPLORING')
        self.observe(node, bin_record, first, second, visible=3)
        self.assertEqual(plan.active_object, second['label'])
        plan.service('stop_navigation', True)
        self.assertEqual(plan.navigation('IDLE'), ['approach_velocity', 'spawn_approach'])

    def test_after_drop_reuses_object_seen_while_carrying_or_explores(self):
        cases = ((False, None, 0., None), (True, None, 0., 'object'),
                 (True, 3, 1., 'object'), (True, 3, 0., 'object'))
        for discovered, visible, delay, purpose in cases:
            with self.subTest(discovered=discovered, visible=visible, delay=delay):
                node = self.manager()
                bin_record = dict(id=1, label='trashbox')
                black = dict(id=2, label='blacklego')
                green = dict(id=3, label='greenblock')
                self.observe(node, bin_record, black, visible=2)
                node.plan.state = 'NAVIGATING_BIN'
                node.effects.clear()
                self.observe(node, bin_record, black, *([green] if discovered else []), visible=visible)
                self.assertEqual(node.effects, [])
                node.plan.state = 'DROPPING_IN_BIN'
                self.assertEqual(node.plan.child_exit('bin_drop', 0, True), ['hold'])
                self.assertEqual(node.plan.remaining_objects, {'greenblock'})
                node.collection_received -= delay
                if purpose is not None:
                    self.assertTrue(node.select_collection_target())
                    self.assertEqual(node.plan.stop_purpose, purpose)
                    self.assertEqual(node.object_target, green)
                else:
                    self.assertFalse(node.select_collection_target())
                    self.assertEqual(node.plan.ready(), ['hold', 'start_navigation'])

    def test_collection_routes_pickup_then_bin_and_never_uses_home_place(self):
        plan = Mission(collection=True, travel_pose=True, bin_drop_ready=True,
                       requested_objects=('blacklego', 'greenblock'))
        plan.state = 'EXPLORING'
        self.assertEqual(plan.remaining_objects, {'blacklego', 'greenblock'})
        self.assertEqual(plan.target(True, mapped=True, label='greenblock'), [])
        plan.bin_ready = True
        plan.target(True, mapped=True, label='greenblock')
        self.assertEqual(plan.navigation('IDLE'), [])
        self.assertEqual(plan.service('stop_navigation', True), [])
        self.assertEqual(plan.navigation('IDLE'), ['hold', 'navigate_landmark'])
        self.assertEqual(plan.landmark_result(True), ['approach_velocity', 'spawn_approach'])
        self.assertEqual(plan.child_exit('approach', 0, True), ['hold', 'spawn_grasp'])
        self.assertEqual(plan.child_exit('grasp', 0, True), ['hold', 'spawn_carry_pose'])
        self.assertEqual(plan.child_exit('carry_pose', 0, True), ['hold', 'navigate_landmark'])
        self.assertEqual(plan.landmark_result(True), ['approach_velocity', 'spawn_bin_approach'])
        self.assertEqual(plan.child_exit('bin_approach', 0, True), ['hold', 'spawn_bin_drop'])
        self.assertEqual(plan.child_exit('bin_drop', 0, True), ['hold', 'spawn_approach_pose'])
        self.assertFalse(plan.collection_complete)
        self.assertEqual(plan.remaining_objects, {'blacklego'})
        plan.child_exit('approach_pose', 0, True)
        self.assertEqual(plan.target(True, mapped=True, label='greenblock'), [])
        self.assertEqual(plan.target(True, mapped=True, label='blacklego'), ['hold', 'kill_child', 'stop_navigation'])
        plan.service('stop_navigation', True)
        plan.navigation('IDLE')
        plan.landmark_result(True)
        plan.child_exit('approach', 0, True)
        plan.child_exit('grasp', 0, True)
        plan.child_exit('carry_pose', 0, True)
        plan.landmark_result(True)
        plan.child_exit('bin_approach', 0, True)
        self.assertEqual(plan.child_exit('bin_drop', 0, True), ['hold', 'return_home'])
        self.assertTrue(plan.collection_complete)
        plan.service('return_home', True)
        self.assertEqual(plan.navigation('HOME_REACHED'), ['hold'])
        self.assertEqual(plan.state, 'DONE')

    def test_missing_calibration_or_bin_alignment_preserves_hold(self):
        for marker in (False, True):
            plan = Mission(collection=True)
            plan.seek_bin()
            plan.landmark_result(True)
            effects = plan.child_exit('bin_approach', 0, marker)
            self.assertEqual(effects, ['hold', 'kill_child', 'stop_navigation'])
            self.assertEqual(plan.state, 'RECOVERY_REQUIRED')

    def test_grasp_timeout_without_lift_routes_to_bin_after_arm_return(self):
        node = self.manager()
        node.plan.state = 'GRASPING'
        node.plan.active_object = 'blacklego'
        node.object_target = dict(id=4, label='blacklego')
        node.plan.bin_ready = True
        node.child_marker = False
        node.grasp_deadline_ns = 70_000_000_000
        node.last_clock = 69_999_999_999
        node.check_stage_deadline(3600.)
        self.assertEqual(node.effects, [])
        node.last_clock += 1
        node.check_stage_deadline(3601.)
        node.check_stage_deadline(3602.)
        self.assertEqual(node.effects, ['hold', 'kill_child', 'spawn_carry'])
        self.assertEqual(node.plan.child_exit('carry', 0, True), ['hold', 'navigate_landmark'])
        self.assertEqual(node.plan.state, 'NAVIGATING_BIN')
        self.assertEqual(node.plan.active_object, 'blacklego')
        self.assertEqual(node.plan.completed_picks, 0)

    def test_real_grasp_deadline_returns_arm_without_ending_mission(self):
        node = self.manager()
        node.config['environment'] = 'real'
        node.plan.state = 'GRASPING'
        node.child_marker = False
        node.grasp_deadline_ns = 60_000_000_000
        node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=60_000_000_000))
        node.check_stage_deadline(60.)
        self.assertEqual(node.effects, ['hold', 'kill_child', 'spawn_carry'])
        self.assertEqual(node.plan.state, 'RESETTING_GRASP')

    def test_timeout_after_lift_routes_to_bin_without_reapproaching_held_lego(self):
        node = self.manager()
        del node.drain
        node.plan.travel_pose = True
        node.plan.active_object = 'yellowlego'
        node.plan.state = 'GRASPING'
        node.child_kind, node.child_marker = 'grasp', False
        node.lines = queue.Queue()
        node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        node.lines.put(('grasp', '[LIFT] Gripper target 0.5 rad until HOME'))
        node.drain()
        self.assertFalse(node.child_marker)
        node.grasp_deadline_ns = node.last_clock = 60_000_000_000
        node.check_stage_deadline(100.)
        self.assertEqual(node.effects, ['hold', 'kill_child', 'spawn_carry'])
        self.assertEqual(node.plan.child_exit('carry', 0, True), ['hold', 'spawn_carry_pose'])
        self.assertEqual(node.plan.child_exit('carry_pose', 0, True), ['hold', 'navigate_landmark'])
        self.assertEqual(node.plan.state, 'NAVIGATING_BIN')
        self.assertEqual(node.plan.completed_picks, 0)

    def test_isaac_stage_duration_does_not_end_the_mission(self):
        node = self.manager()
        node.entered = 0.
        for state in ('SETTING_APPROACH_POSE', 'SETTING_CARRY_POSE',
                      'NAVIGATING_BIN', 'NAVIGATING_OBJECT', 'GRASPING', 'CARRYING_HOME',
                      'ALIGNING_BIN', 'DROPPING_IN_BIN', 'RETURNING_HOME'):
            node.plan.state = state
            node.check_stage_deadline(3600.)
            self.assertEqual(node.plan.state, state)
            self.assertEqual(node.effects, [])

    def test_bin_alignment_survives_timeout_and_restarts_on_sensor_loss(self):
        node = self.manager()
        node.plan.state = 'ALIGNING_BIN'
        node.entered = 0.
        node.check_stage_deadline(3600.)
        self.assertEqual(node.effects, [])
        node.child = SimpleNamespace(poll=lambda: 0, returncode=0, stdout=SimpleNamespace(close=lambda: None))
        node.child_thread = SimpleNamespace(is_alive=lambda: False)
        node.child_kind = 'bin_approach'
        node.child_marker = False
        node.approach_loss = 'Depth timeout.'
        self.assertTrue(node.finish_stage_process())
        self.assertEqual(node.plan.state, 'ALIGNING_BIN')
        self.assertEqual(node.effects, ['approach_velocity', 'spawn_bin_approach'])

    def test_missing_map_tf_allows_only_fresh_matching_bin_measurements(self):
        node = self.manager()
        node.plan.bin_ready = True
        node.plan.state = 'ALIGNING_BIN'
        node.bin_target = dict(id=2, label='trashbox')
        sent = []
        node.align_status.publish = lambda msg: sent.append(json.loads(msg.data))
        view = dict(class_name='trashbox', depth_valid=True, base_valid=True, found=True,
                    stale=False, age_sec=.05, target_xyz_base=[.32, .001, 0.])
        for extra in ({}, {'stale': True}, {'landmark_id': 3}, {'depth_valid': False},
                      {'base_valid': False}, {'class_name': 'redblock'}):
            node.collection_observation(SimpleNamespace(data=json.dumps(dict(
                frame='map', landmarks=[], observations=[], bin_view=dict(view, **extra)))))
            self.assertEqual(sent[-1]['found'], not extra)

    def test_bin_uses_approach_window_only_until_entry(self):
        node = self.manager()
        node.plan.bin_ready = True
        node.plan.state = 'ALIGNING_BIN'
        node.bin_target = dict(id=2, label='trashbox')
        sent = []
        node.align_status.publish = lambda msg: sent.append(json.loads(msg.data))
        for box, align_only in [([1, 1, 18, 30], True), ([20, 10, 60, 30], True),
                                ([580, 11, 621, 30], True), ([20, 11, 60, 30], False),
                                ([1, 1, 18, 30], False)]:
            view = dict(landmark_id=2, found=True, width=640, height=360, box=box,
                        stamp=dict(sec=1, nanosec=0), depth_valid=True, base_valid=True)
            node.collection_observation(SimpleNamespace(data=json.dumps(dict(
                frame='map', landmarks=[node.bin_target], observations=[view]))))
            self.assertEqual(sent[-1].get('align_only', False), align_only)

    def test_failed_drop_cannot_trigger_home(self):
        plan = Mission(collection=True, requested_objects=('blacklego',))
        plan.active_object = 'blacklego'
        plan.state = 'DROPPING_IN_BIN'
        self.assertNotIn('return_home', plan.child_exit('bin_drop', 0, False))
        self.assertFalse(plan.collection_complete)
        self.assertEqual(plan.state, 'RECOVERY_REQUIRED')

    def test_real_bin_measurement_precedes_drop(self):
        node = self.manager()
        del node.drain
        node.config['environment'] = 'real'
        node.plan.bin_drop_ready = True
        node.plan.state = 'ALIGNING_BIN'
        node.child_kind, node.child_marker = 'bin_approach', False
        node.lines = queue.Queue()
        node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        node.lines.put(('bin_approach', '[BIN FRONT X] 0.246800'))
        node.lines.put(('bin_approach', '[APPROACH DONE] Center, distance and zero velocity confirmed.'))
        node.drain()
        self.assertAlmostEqual(node.bin_measured_x, .2468)
        self.assertEqual(node.plan.child_exit('bin_approach', 0, node.child_marker), ['hold', 'spawn_bin_drop'])

    def test_isaac_bin_drop_uses_place_completion_marker(self):
        node = self.manager()
        del node.drain
        node.plan.active_object = 'blacklego'
        node.child_kind, node.child_marker = 'bin_drop', False
        node.lines = queue.Queue()
        node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        for line, valid in (('[PLACE] open gripper to release', False),
                            ('[PLACE DONE] Release and return trajectory completed.', True)):
            node.lines.put(('bin_drop', line))
            node.drain()
            self.assertEqual(node.child_marker, valid)

    def test_goal_stops_on_observed_side_and_faces_object(self):
        self.assertEqual(landmark_goal(dict(position=(3., 2., .30), origin=(2., 2.)), .7), (2.3, 2., 0.))

    def test_collection_returns_home_only_after_all_requested_classes(self):
        labels = ['blacklego', 'yellowlego', 'whitelego', 'redblock', 'blueblock', 'greenblock']
        for count in range(1, len(labels) + 1):
            with self.subTest(count=count):
                requested = parse_collection_objects(', '.join(labels[:count]))
                self.assertEqual(requested, labels[:count])
                self.assertEqual(parse_collection_objects(requested), requested)
                plan = Mission(collection=True, travel_pose=True, bin_drop_ready=True, requested_objects=requested)
                plan.state = 'EXPLORING'
                plan.bin_ready = True
                for i, label in enumerate(reversed(requested), 1):
                    plan.target(True, mapped=True, label=label)
                    plan.service('stop_navigation', True)
                    plan.navigation('IDLE')
                    plan.landmark_result(True)
                    for stage in ('approach', 'grasp', 'carry_pose'):
                        plan.child_exit(stage, 0, True)
                    plan.landmark_result(True)
                    plan.child_exit('bin_approach', 0, True)
                    effects = plan.child_exit('bin_drop', 0, True)
                    self.assertEqual(plan.completed_picks, i)
                    self.assertEqual(plan.remaining_objects, set(requested[:-i]))
                    if i < count:
                        self.assertEqual(effects, ['hold', 'spawn_approach_pose'])
                        plan.child_exit('approach_pose', 0, True)
                    else:
                        self.assertEqual(effects, ['hold', 'return_home'])
                plan.service('return_home', True)
                plan.navigation('HOME_REACHED')
                self.assertEqual(plan.state, 'DONE')

    def test_invalid_collection_labels(self):
        for invalid in ('', [], 'blacklego,', 'blacklego, BLACKLEGO', 'blacklego,trashbox', 'unknown',
                        'blacklego,yellowlego,whitelego,redblock,blueblock,greenblock,redblock'):
            with self.assertRaises(ValueError):
                parse_collection_objects(invalid)

    def test_operator_home_request_cannot_interrupt_unfinished_collection(self):
        tree = ast.parse((SCRIPTS / 'mission_manager.py').read_text(encoding='utf-8'))
        callback = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == 'home_cb')
        scope = {'Mission': Mission}
        exec(compile(ast.Module(body=[callback], type_ignores=[]), '<home>', 'exec'), scope)
        plan = Mission(collection=True, requested_objects=('blacklego', 'greenblock'))
        plan.state, plan.completed_picks = 'EXPLORING', 1
        plan.collected_objects.add('blacklego')
        node = SimpleNamespace(home=True, drive_fault=None, plan=plan)
        result = scope['home_cb'](node, None, SimpleNamespace())
        self.assertFalse(result.success)
        self.assertEqual(plan.state, 'EXPLORING')


if __name__ == '__main__':
    unittest.main()
