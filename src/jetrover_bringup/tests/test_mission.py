import ast
from copy import deepcopy
import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import os
import math
import queue
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch
import yaml
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'scripts' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = load('mission_core')
config_helper = load('bringup_config')


class MissionTests(unittest.TestCase):
    def test_lost_approach_resumes_navigation_without_grasp(self):
        m = core.Mission(True)
        m.state = 'APPROACHING'
        effects = m.approach_lost()
        self.assertEqual(effects, ['hold', 'kill_child', 'start_navigation'])
        self.assertEqual(m.state, 'STARTING_EXPLORATION')
        self.assertEqual(m.service('start_navigation', True), ['navigation_velocity'])
        self.assertEqual(m.state, 'EXPLORING')
        self.assertEqual(m.approach_lost(), [])

    def test_travel_pose_runs_before_start_resume_and_return(self):
        m = core.Mission(True, travel_pose=True)
        self.assertEqual(m.prepare(), ['hold', 'spawn_approach_pose'])
        self.assertEqual(m.ready(), [])
        self.assertEqual(m.child_exit('approach_pose', 0, True), ['hold'])
        self.assertEqual(m.ready(), ['hold', 'start_navigation'])
        m.service('start_navigation', True)
        m.target(True)
        m.service('stop_navigation', True)
        m.navigation('IDLE')
        self.assertEqual(m.approach_lost(), ['hold', 'kill_child', 'spawn_approach_pose'])
        self.assertEqual(m.child_exit('approach_pose', 0, True), ['hold'])
        self.assertEqual(m.ready(), ['hold', 'start_navigation'])
        m.service('start_navigation', True)
        m.target(True)
        m.service('stop_navigation', True)
        m.navigation('IDLE')
        self.assertEqual(m.child_exit('approach', 0, True), ['hold', 'spawn_grasp'])
        self.assertEqual(m.child_exit('grasp', 0, True), ['hold', 'spawn_carry_pose'])
        self.assertEqual(m.service('return_home', True), [])
        self.assertEqual(m.child_exit('carry_pose', 0, True), ['hold', 'return_home'])

    def exploring(self):
        m = core.Mission(True)
        self.assertIn('start_navigation', m.ready())
        self.assertEqual(m.service('start_navigation', True), ['navigation_velocity'])
        return m

    def approach(self):
        m = self.exploring()
        m.target(True)
        m.service('stop_navigation', True)
        self.assertIn('spawn_approach', m.navigation('IDLE'))
        return m

    def test_full_sequence_and_home_result(self):
        m = self.approach()
        self.assertIn('spawn_grasp', m.child_exit('approach', 0, True))
        self.assertEqual(m.child_exit('grasp', 0, True), ['hold', 'return_home'])
        self.assertEqual(m.state, 'REQUESTING_HOME')
        self.assertEqual(m.navigation('HOME_REACHED'), [])
        self.assertEqual(m.child_exit('carry', 0, True), [])
        self.assertNotEqual(m.state, 'DONE')
        self.assertEqual(m.service('return_home', True), ['navigation_velocity'])
        self.assertEqual(m.navigation('HOME_REACHED'), ['hold'])
        self.assertEqual(m.state, 'DONE')
        self.assertEqual(m.navigation('HOME_REACHED'), [])

    def test_startup_can_keep_current_arm_pose_with_travel_pose_enabled(self):
        m = core.Mission(True, travel_pose=True, prepare_on_start=False)
        self.assertEqual(m.prepare(), [])
        self.assertEqual(m.ready(), ['hold', 'start_navigation'])
        m.state = 'GRASPING'
        self.assertEqual(m.child_exit('grasp', 0, True), ['hold', 'spawn_carry_pose'])

    def test_unconfirmed_carry_pose_never_starts_return_drive(self):
        m = core.Mission(True, travel_pose=True)
        m.state = 'GRASPING'
        m.child_exit('grasp', 0, True)
        self.assertEqual(m.child_exit('carry_pose', 0, False), ['hold', 'kill_child', 'stop_navigation'])
        self.assertEqual(m.state, 'FAILED')

    def test_manual_return_without_grasp_does_not_release(self):
        m = self.exploring()
        m.stop('home')
        m.service('stop_navigation', True)
        self.assertIn('spawn_carry', m.navigation('IDLE'))
        m.child_exit('carry', 0, True)
        m.service('return_home', True)
        self.assertEqual(m.navigation('HOME_REACHED'), ['hold'])
        self.assertEqual(m.state, 'DONE')

    def test_latched_idle_and_acceptance_are_not_stop_completion(self):
        m = self.exploring()
        m.navigation('IDLE')
        m.target(True)
        self.assertEqual(m.navigation('IDLE'), [])
        self.assertEqual(m.service('stop_navigation', True), [])
        self.assertEqual(m.state, 'STOPPING_NAVIGATION')
        self.assertEqual(m.navigation('WAITING_FRONTIER_STOP'), [])
        self.assertIn('spawn_approach', m.navigation('IDLE'))

    def test_child_failures_never_start_next_stage(self):
        for code, marker in [(1, True), (0, False), (130, False)]:
            m = self.approach()
            effects = m.child_exit('approach', code, marker)
            self.assertEqual(m.state, 'FAILED')
            self.assertIn('hold', effects)
            self.assertNotIn('spawn_check', effects)
            self.assertEqual(m.child_exit('approach', 0, True), [])

    def test_return_rejection_or_failure_holds(self):
        for failure in ('rejected', 'HOME_FAILED', 'GOAL_REJECTED'):
            m = self.approach()
            m.child_exit('approach', 0, True)
            m.child_exit('grasp', 0, True)
            m.child_exit('carry', 0, True)
            effects = m.service('return_home', failure != 'rejected')
            if failure != 'rejected':
                effects = m.navigation(failure)
            self.assertEqual(m.state, 'FAILED')
            self.assertIn('hold', effects)

    def test_default_idle_and_wrong_stage_events(self):
        m = core.Mission()
        self.assertEqual(m.ready(), [])
        self.assertEqual(m.target(True), [])
        self.assertEqual(m.child_exit('grasp', 0, True), [])
        self.assertEqual(m.navigation('HOME_REACHED'), [])

    def test_obsolete_carry_result_does_not_interrupt_return(self):
        m = self.approach()
        m.child_exit('approach', 0, True)
        m.child_exit('grasp', 0, True)
        effects = m.child_exit('carry', 1, False)
        self.assertEqual(m.state, 'REQUESTING_HOME')
        self.assertEqual(effects, [])

    def test_clock_reset_aborts(self):
        m = self.exploring()
        self.assertIn('hold', m.navigation('CLOCK_RESET_RESTART_REQUIRED'))
        self.assertEqual(m.state, 'FAILED')
        self.assertEqual(m.navigation('CLOCK_RESET_RESTART_REQUIRED'), [])
        self.assertEqual(m.fail('Repeated failure'), [])

    def test_held_velocity_never_replays_old_navigation(self):
        s = core.VelocitySelection(2.)
        s.select('navigation', 0)
        s.receive('navigation', 'nav', .1)
        self.assertEqual(s.output(.2), 'nav')
        s.select('hold', .3)
        self.assertIsNone(s.output(.3))
        s.select('approach', .4)
        self.assertIsNone(s.output(.4))
        s.receive('navigation', 'old-nav', .5)
        self.assertIsNone(s.output(.5))
        s.receive('approach', 'approach', .6)
        self.assertEqual(s.output(.7), 'approach')
        self.assertIsNone(s.output(3.))

    def test_velocity_heartbeat_and_data_expire_independently(self):
        s = core.VelocitySelection(2.)
        s.select('navigation', 0)
        s.receive('navigation', 'nav', 1.9)
        self.assertIsNone(s.output(2.1))
        s.select('navigation', 2.2)
        self.assertEqual(s.output(2.3), 'nav')
        s.select('navigation', 3.9)
        self.assertIsNone(s.output(4.))


class ConfigTests(unittest.TestCase):
    def test_manager_constructs_without_overwriting_node_service_property(self):
        class FakeNode:
            def __init__(self, name): pass
            @property
            def services(self): return iter(())
            def create_publisher(self, *a, **k): return Mock()
            def create_subscription(self, *a, **k): return Mock()
            def create_service(self, *a, **k): return Mock()
            def create_timer(self, *a, **k): return Mock()

            def create_client(self, *a, **k):
                client = Mock()
                client.service_is_ready.return_value = False
                return client

            def get_logger(self): return Mock()
            def get_clock(self): return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1))
        tree = ast.parse((ROOT / 'scripts/mission_manager.py').read_text(encoding='utf-8'))
        manager = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Manager')
        ns = dict(rclpy=SimpleNamespace(ok=lambda: True), Node=FakeNode, Mission=core.Mission, TargetWindow=core.TargetWindow, time=time, Path=Path, json=json,
                  ThreadPoolExecutor=ThreadPoolExecutor, queue=queue, threading=threading,
                  QoSProfile=Mock(), DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1),
                  String=lambda **k: SimpleNamespace(**k), PoseStamped=object, Trigger=SimpleNamespace(Request=object),
                  Clock=Mock(), ClockType=SimpleNamespace(STEADY_TIME=1), datetime=datetime, timezone=timezone, os=os, math=math)
        exec(compile(ast.Module(body=[manager], type_ignores=[]), '<manager>', 'exec'), ns)
        with tempfile.TemporaryDirectory(dir=ROOT / 'tests', prefix='manager_') as d:
            self.assertTrue(Path(d).resolve().is_relative_to(ROOT.resolve()))
            c = yaml.safe_load((ROOT / 'config/isaac.yaml').read_text(encoding='utf-8'))
            c['run_dir'] = d
            c['collection']['enabled'] = False
            node = ns['Manager'](c, False)
            node.health = Mock(return_value=True)
            self.assertEqual(node.plan.state, 'IDLE')
            self.assertTrue(node.plan.approach_pose_ready)
            node.step()
            self.assertEqual(set(node.nav_clients), {
                             'start_navigation', 'stop_navigation', 'return_home'})
            # A STOP arriving while START is in flight must be sent AFTER it,
            # and the obsolete START reply must never enable navigation.
            start = node.nav_clients['start_navigation']
            stop = node.nav_clients['stop_navigation']
            start.service_is_ready.return_value = True
            stop.service_is_ready.return_value = True
            start_future = Mock()
            start_future.done.return_value = False
            start_future.result.return_value = SimpleNamespace(success=True)
            start.call_async.return_value = start_future
            stop_future = Mock()
            stop_future.done.return_value = False
            stop.call_async.return_value = stop_future
            node.plan.state = 'STARTING_EXPLORATION'
            node.request('start_navigation')
            node.step()
            node.apply(node.plan.stop('home'))
            node.step()
            stop.call_async.assert_not_called()
            start_future.done.return_value = True
            node.step()
            self.assertEqual(node.plan.state, 'STOPPING_NAVIGATION')
            self.assertEqual(node.mode, 'hold')
            node.step()
            stop.call_async.assert_called_once()
            # RGB stops exploration even if depth is momentarily unavailable.
            # A subsequent lost frame cannot erase the already requested stop.
            node.plan.state = 'EXPLORING'
            target = dict(found=True, stale=False, class_name='redblock', age_sec=.05,
                          depth_valid=False, base_valid=False, width=640, height=360,
                          box=[10, 100, 40, 150], stamp=dict(sec=1, nanosec=0))
            node.detection(SimpleNamespace(data=json.dumps(target)))
            self.assertEqual(node.plan.state, 'EXPLORING')
            target.update(box=[200, 100, 240, 150], stamp=dict(sec=2, nanosec=0))
            node.detection(SimpleNamespace(data=json.dumps(target)))
            self.assertEqual(node.plan.state, 'STOPPING_NAVIGATION')
            self.assertEqual(node.mode, 'hold')
            node.detection(SimpleNamespace(data=json.dumps(dict(found=False))))
            self.assertEqual(node.plan.state, 'STOPPING_NAVIGATION')
            self.assertEqual(node.target_counts['EXPLORING:accepted'], 1)
            self.assertTrue((Path(d) / 'target_handover_evidence.json').is_file())
            node.pending = None
            node.pending_kind = None
            node.plan.state = 'EXPLORING'
            node.mode = 'navigation'
            node.valid_target = lambda: False
            node.target_time = 0.
            node.entered = 90.
            with patch.object(time, 'monotonic', return_value=99.):
                node.step()
            self.assertEqual(node.mode,'navigation')
            self.assertIsNone(node.wait_since)
            node.drive_fault='odometry_missing_or_stale'
            with patch.object(time, 'monotonic', return_value=100.):
                node.step()
            self.assertEqual(node.mode, 'hold')
            self.assertEqual(node.plan.state, 'EXPLORING')
            node.drive_fault=None
            node.target_time = 101.
            with patch.object(time, 'monotonic', return_value=101.):
                node.step()
            self.assertEqual(node.mode, 'hold')
            node.target_time = 102.1
            with patch.object(time, 'monotonic', return_value=102.1):
                node.step()
            self.assertEqual(node.mode, 'navigation')
            self.assertIsNone(node.wait_since)
            node.wait_since = 103.
            node.wait_mode = 'navigation'
            node.stop_cb(None, SimpleNamespace())
            self.assertEqual(node.plan.state, 'FAILED')
            self.assertIsNone(node.wait_since)
            self.assertEqual(node.mode, 'hold')
            node.home = True
            self.assertFalse(node.home_cb(None, SimpleNamespace()).success)
            self.assertEqual(node.plan.state, 'FAILED')
            # Repeated return requests cannot kill/relaunch an active arm child.
            node.plan.state = 'CARRYING_HOME'
            self.assertTrue(node.home_cb(None, SimpleNamespace()).success)
            self.assertEqual(node.plan.state, 'CARRYING_HOME')
            node.config['environment'] = 'real'
            # A real base fault must not suspend the independent shoulder deadline.
            node.plan.state = 'SETTING_CARRY_POSE'
            node.entered = 100.
            node.drive_fault = 'odometry_missing_or_stale'
            with patch.object(time, 'monotonic', return_value=126.):
                node.step()
            self.assertEqual(node.plan.state, 'FAILED')
            # Waiting for policy/RGB cannot renew the outer grasp deadline forever.
            node.drive_fault = None
            node.plan.state = 'GRASPING'
            node.entered = 0.
            node.child = Mock()
            node.child_waits.add('POLICY')
            with patch.object(node, 'kill_child'):
                node.check_stage_deadline(c['timeouts']['grasp'] + 1.)
            self.assertEqual(node.plan.state, 'RECOVERY_REQUIRED')
            node.child = None
            node.close()

    def test_real_topics_from_reference_are_not_isaac_aliases(self):
        c = yaml.safe_load((ROOT / 'config/real.yaml').read_text(encoding='utf-8'))
        self.assertEqual(c['topics']['cmd_vel'], '/controller/cmd_vel')
        self.assertEqual(c['topics']['rgb'], '/depth_cam/rgb/image_raw')
        self.assertEqual(c['frames']['base'], 'base_footprint')
        self.assertEqual(c['topics']['arm_commands'], '/jetrover/arm/commands')
        self.assertEqual(c['topics']['clock'], '/jetrover/arm/clock')
        config_helper.validate(c)

    def test_shared_grasp_and_bin_settings(self):
        shares = {name: ROOT.parent / name for name in (
            'jetrover_navigation', 'jetrover_vision', 'jetrover_manipulation')}
        for environment in ('isaac', 'real'):
            with self.subTest(environment=environment), tempfile.TemporaryDirectory(dir=ROOT / 'tests') as tmp:
                config = yaml.safe_load((ROOT / 'config' / f'{environment}.yaml').read_text(encoding='utf-8'))
                prepared = config_helper.prepare(config, shares, shares, Path(tmp) / 'trial')
                grasp = prepared['commands']['grasp']
                self.assertEqual(float(grasp[grasp.index('--seconds') + 1]), 60.)
                self.assertEqual(grasp[grasp.index('--chunk-steps') + 1], '50')
                self.assertIn('--async', grasp)
                self.assertIn('--hold-after-return', grasp)
                drop = prepared['commands']['bin_drop']
                self.assertEqual(Path(drop[2]).name, 'place_client')
                self.assertEqual(yaml.safe_load(Path(drop[drop.index('--config') + 1]).read_text(encoding='utf-8'))['hold_rad'], .5)

    def test_real_adapter_and_place_are_selected(self):
        c = yaml.safe_load((ROOT / 'config/real.yaml').read_text(encoding='utf-8'))
        project = ROOT.parent
        shares = {n: project / n for n in ('jetrover_navigation',
                                           'jetrover_vision', 'jetrover_manipulation')}
        with tempfile.TemporaryDirectory(dir=ROOT / 'tests') as temp:
            result = config_helper.prepare(c, shares, shares, Path(temp) / 'trial')
            self.assertIn('servo_adapter', result['paths'])
            self.assertNotIn('place', result['commands'])
            self.assertEqual(Path(result['commands']['bin_drop'][2]).name, 'place_client')
            self.assertNotIn('grasp_pose', result['commands'])
            travel = result['commands']['approach_pose']
            self.assertEqual(Path(travel[2]).name, 'travel_pose')
            self.assertEqual(travel[3:], ['--command-topic', '/servo_controller', '--wrist-pulse', '272'])
            self.assertEqual(result['commands']['carry_pose'], travel + ['--gripper-pulse', '540'])
            self.assertNotIn('--lower-at-distance', result['commands']['approach'])
            approach = result['commands']['approach']
            self.assertEqual(approach[approach.index('--distance') + 1], '0.296')
            self.assertEqual(approach[approach.index('--camera-depth-offset') + 1], '0.0')
            self.assertEqual(approach[approach.index('--slowdown-distance') + 1], '0.06')
            self.assertEqual(approach[approach.index('--center-margin') + 1], '0.02')
            self.assertEqual(approach[approach.index('--wrist-goal') + 1], '1.1938')
            adapter = yaml.safe_load(Path(result['paths']['servo_adapter']).read_text())
            self.assertEqual(adapter['servo_topic'], '/servo_controller')
            self.assertEqual(adapter['state_topic'], c['topics']['joint_states'])

    def test_real_collection_keeps_hardware_interfaces_and_requires_real_drop(self):
        config = yaml.safe_load((ROOT / 'config/real.yaml').read_text(encoding='utf-8'))
        shares = {name: ROOT.parent / name for name in (
            'jetrover_bringup', 'jetrover_manipulation', 'jetrover_navigation', 'jetrover_vision')}
        with tempfile.TemporaryDirectory(dir=ROOT / 'tests') as tmp:
            run = config_helper.prepare(config, shares, shares, Path(tmp) / 'real')
            cmds = run['commands']
            self.assertIn('--bin-drop', cmds['bin_drop'])
            self.assertIn(run['paths']['bin_drop'], cmds['bin_drop'])
            self.assertTrue(run['bin_uses_front_x'])
            self.assertNotIn('--bin-front-x', cmds['bin_drop'])  # supplied after alignment
            for kind in ('approach', 'bin_approach'):
                cmd = cmds[kind]
                for flag, value in (('--use-sim-time', 'false'), ('--base-frame', 'base_footprint'),
                                    ('--status-topic', '/vision/collection_target'),
                                    ('--distance-reference', 'camera' if kind == 'approach' else 'base')):
                    self.assertEqual(cmd[cmd.index(flag) + 1], value)
            bin_cmd = cmds['bin_approach']
            self.assertEqual(bin_cmd[bin_cmd.index('--distance') + 1], '0.25')
            self.assertEqual(bin_cmd[bin_cmd.index('--target-x') + 1], '0.25')
            self.assertEqual(bin_cmd[bin_cmd.index('--forward-speed') + 1], '0.04')
            self.assertEqual(bin_cmd[bin_cmd.index('--base-tolerance') + 1], '0.012')
            self.assertNotIn('--wrist-goal', bin_cmd)
            self.assertIn('--hold-after-return', cmds['grasp'])
            self.assertIn('/jetrover/arm/clock', cmds['grasp'])
            self.assertIn('real', cmds['grasp'])
            self.assertNotIn('/isaac-sim/', json.dumps(cmds))
            def settings(name):
                return yaml.safe_load(Path(run['paths'][name]).read_text(encoding='utf-8'))
            self.assertEqual(settings('bin_drop')['joint_topic'], '/jetrover/arm/joint_states')
            self.assertEqual(settings('bin_drop')['command_topic'], '/jetrover/arm/commands')
            self.assertEqual(settings('bin_drop')['environment'], 'real')
            self.assertNotIn('return_knots_rad', settings('placement'))
            self.assertEqual(settings('placement')['home_rad'], config['placement']['home_rad'])
            detector = settings('detector')['jetrover_detector']['ros__parameters']
            self.assertFalse(detector['use_sim_time'])
            self.assertEqual(detector['rgb_topic'], config['topics']['rgb'])
            frontier = settings('frontier')['frontier_explorer']['ros__parameters']
            self.assertFalse(frontier['use_sim_time'])
            self.assertEqual(frontier['robot_base_frame'], 'base_footprint')
            self.assertEqual(frontier['max_linear_speed_vmax'], config['motion']['linear_speed'])
            config['collection']['drop_config'] = 'package://jetrover_manipulation/config/bin_drop_isaac.yaml'
            with self.assertRaisesRegex(ValueError, 'Bin drop calibration'):
                config_helper.prepare(config, shares, shares, Path(tmp) / 'mismatch')

            config['collection'].pop('bin_approach')
            config['collection']['bin_distance'] = .45
            fixture = Path(tmp) / 'test_only.yaml'
            fixture.write_text(yaml.safe_dump(dict(
                environment='real', bin_distance=.45, distance_reference='camera',
                return_knots_rad=[config['placement']['home_rad']] * 7)), encoding='utf-8')
            config['collection']['drop_config'] = str(fixture)
            run = config_helper.prepare(config, shares, shares, Path(tmp) / 'configured')
            drop = run['commands']['bin_drop']
            self.assertIn('--bin-drop', drop)
            self.assertNotIn('--bin-front-x', drop)
            self.assertEqual(settings('bin_drop')['command_topic'], '/jetrover/arm/commands')

    def test_velocity_wiring_rejects_competing_direct_outputs(self):
        c = yaml.safe_load((ROOT / 'config/isaac.yaml').read_text(encoding='utf-8'))
        c['topics']['nav_velocity'] = c['topics']['cmd_vel']
        with self.assertRaisesRegex(ValueError, 'separate'):
            config_helper.validate(c)

    def test_generated_config_maps_every_physical_interface(self):
        c = yaml.safe_load((ROOT / 'config/isaac.yaml').read_text(encoding='utf-8'))
        c['frames'].update(base='test_base', odom='test_odom', map='test_map', lidar='test_laser')
        c['collection']['objects'] = 'blacklego,greenblock'
        for key in ('cmd_vel', 'odom', 'scan_raw', 'scan', 'rgb', 'depth', 'color_info', 'depth_info', 'joint_states', 'arm_commands', 'clock'):
            c['topics'][key] = '/test/' + key
        packages = ['jetrover_navigation', 'jetrover_vision', 'jetrover_manipulation']
        shares = {p: ROOT.parent / p for p in packages}
        with tempfile.TemporaryDirectory(dir=ROOT / 'tests', prefix='generated_') as d:
            self.assertTrue(Path(d).resolve().is_relative_to(ROOT.resolve()))
            prepared = config_helper.prepare(
                c, shares, {p: Path('/installed') for p in packages}, Path(d) / 'trial')
            nav = yaml.safe_load(Path(prepared['paths']['nav2']).read_text())
            self.assertEqual(nav['bt_navigator']['ros__parameters']['odom_topic'], '/test/odom')
            self.assertEqual(nav['bt_navigator']['ros__parameters']
                             ['robot_base_frame'], 'test_base')
            detector = yaml.safe_load(Path(prepared['paths']['detector']).read_text())[
                'jetrover_detector']['ros__parameters']
            self.assertEqual(detector['rgb_topic'], '/test/rgb')
            self.assertEqual(detector['depth_topic'], '/test/depth')
            self.assertEqual(detector['base_frame'], 'test_base')
            self.assertEqual(detector['map_frame'], 'test_map')
            self.assertEqual(detector['trashbox_class'], 'trashbox')
            self.assertEqual(detector['collection_classes'], ['blacklego', 'greenblock'])
            self.assertEqual(detector['target_class'], 'blacklego')
            self.assertEqual(detector['confidence'], 0.25)
            self.assertTrue(detector['depth_use_grasp_roi'])
            for name in ('grasp',):
                cmd = prepared['commands'][name]
                self.assertIn('/test/joint_states', cmd)
                self.assertIn('/test/arm_commands', cmd)
                self.assertFalse(any('/tools/' in str(arg) for arg in cmd))
            place = yaml.safe_load(Path(prepared['paths']['placement']).read_text())
            self.assertEqual(place['command_topic'], '/test/arm_commands')
            self.assertEqual(place['joint_topic'], '/test/joint_states')
            self.assertNotIn('place', prepared['commands'])
            self.assertIn('--execute', prepared['commands']['carry'])
            self.assertNotIn('check', prepared['commands'])
            self.assertIn('--carry-only', prepared['commands']['carry'])
            travel = prepared['commands']['approach_pose']
            self.assertEqual(Path(travel[2]).name, 'travel_pose')
            self.assertEqual(travel[3:], ['--command-topic', '/test/arm_commands', '--wrist-rad', '0.955',
                                          '--joint-state-topic', '/test/joint_states', '--clock-topic', '/test/clock'])
            self.assertEqual(prepared['commands']['carry_pose'], travel + ['--gripper-rad', '0.5'])
            self.assertIn('--execute', prepared['commands']['grasp'])
            self.assertIn('--hold-after-return', prepared['commands']['grasp'])
            self.assertIn('--async', prepared['commands']['grasp'])
            self.assertNotIn('--pregrasp-adjust', prepared['commands']['grasp'])
            self.assertIn('/test/' + 'cmd_vel', prepared['topics'].values())
            self.assertIn(c['topics']['approach_velocity'], prepared['commands']['approach'])
            approach = prepared['commands']['approach']
            for option, expected in (('--distance-reference', 'camera'), ('--distance', '0.297'),
                                     ('--slowdown-distance', '0.16'), ('--forward-speed', '0.3'),
                                     ('--crawl-speed', '0.0375'), ('--align-turn-speed', '0.85'),
                                     ('--min-turn-speed', '0.65'), ('--direct-turn-accel', '10.0'),
                                     ('--center-margin', '0.008'), ('--drive-center-margin', '0.045'),
                                     ('--turn-speed', '1.8'), ('--linear-accel', '1.0'),
                                     ('--velocity-mode', 'direct'), ('--use-sim-time', 'true'),
                                     ('--wrist-goal', '1.1938'), ('--camera-depth-offset', '0.0'),
                                     ('--joint-state-topic', '/test/joint_states'),
                                     ('--arm-command-topic', '/test/arm_commands')):
                self.assertEqual(approach[approach.index(option) + 1], expected)
            self.assertNotIn('--target-x', approach)
            bin_approach = prepared['commands']['bin_approach']
            drop = yaml.safe_load(Path(prepared['paths']['bin_drop']).read_text())
            self.assertIn('--bin-drop', prepared['commands']['bin_drop'])
            self.assertEqual(drop['command_topic'], '/test/arm_commands')
            self.assertEqual(drop['distance_reference'], 'base')
            self.assertEqual(bin_approach[bin_approach.index('--distance-reference') + 1], 'base')
            self.assertEqual(float(bin_approach[bin_approach.index('--target-x') + 1]), drop['bin_distance'])
            self.assertEqual(float(bin_approach[bin_approach.index('--base-tolerance') + 1]), .012)
            self.assertNotIn('--bin-overshoot', bin_approach)
            self.assertEqual(drop['return_knots_rad'][-1][3], c['travel_pose']['wrist_rad'])
            for option, expected in (('--turn-speed', '1.8'), ('--forward-speed', '0.42'),
                                     ('--center-margin', '0.02'), ('--drive-center-margin', '0.02'),
                                     ('--crawl-speed', '0.06'), ('--align-turn-speed', '0.9'),
                                     ('--min-turn-speed', '0.5'), ('--slowdown-distance', '0.16'),
                                     ('--linear-accel', '1.8'), ('--direct-turn-accel', '14.0')):
                self.assertEqual(bin_approach[bin_approach.index(option) + 1], expected)

    def test_parse_all_files(self):
        self.assertEqual(ET.parse(ROOT / 'package.xml').getroot().findtext('name'),
                         'jetrover_bringup')
        for p in ROOT.rglob('*.py'):
            ast.parse(p.read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
