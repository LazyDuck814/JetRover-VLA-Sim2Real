#!/usr/bin/env python3
"""Own mission stage processes; completion is checked, grasp success is not inferred."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import time
import urllib.request
import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from mission_core import Mission, TargetWindow, landmark_goal


OBJECT_NAMES = {
    'redblock': 'red cube', 'blueblock': 'blue cube', 'greenblock': 'green cube',
    'blacklego': 'black Lego block', 'whitelego': 'white Lego block', 'yellowlego': 'yellow Lego block',
}


class Manager(Node):
    def __init__(self, config, execute):
        super().__init__('jetrover_mission_manager')
        self.config = config
        travel_pose = bool(config.get('travel_pose'))
        self.collection = config.get('collection', {})
        self.plan = Mission(
            execute, prepare_on_start=config['environment'] == 'real',
            travel_pose=travel_pose,
            collection=self.collection.get('enabled', False),
            bin_drop_ready='bin_drop' in config.get('commands', {}),
            requested_objects=self.collection.get('objects', ()),
        )
        self.entered = self.started = time.monotonic()
        self.require_depth_reacquire = False
        self.mode = 'hold'
        self.home = False
        self.nav_text = ''
        self.target = None
        self.target_time = None
        self.server_ready = False
        self.next_health = 0.
        handover = config.get('target_handover', {})
        margin = handover.get('horizontal_margin', .25)
        if self.plan.collection:
            margin = self.collection.get('approach_rgb_margin', margin)
        self.target_window = TargetWindow(margin,
                                          handover.get('confirm_seconds', 0.), handover.get(
                                              'confirm_frames', 1),
                                          handover.get('top_margin', .1))
        bin_margin = self.collection.get('bin_rgb_margin', .03)
        self.bin_window = TargetWindow(bin_margin, 0., 1, bin_margin)
        self.object_window_entered = False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.health_future = None
        self.pending = None
        self.pending_kind = None
        self.pending_time = 0.
        self.inflight_kind = None
        self.service_retry_at = 0.
        self.child = None
        self.child_kind = None
        self.child_marker = False
        self.child_thread = None
        self.lines = queue.Queue()
        self.closing = False
        self.stage_runs = {}
        self.approach_loss = ''
        self.last_clock = None
        self.grasp_deadline_ns = None
        self.last_ready_missing = None
        self.target_counts = {}
        self.target_samples = []
        self.last_target_sample = 0.
        self.last_target_flush = 0.
        self.log = (Path(config['run_dir']) / 'mission.jsonl').open('x', encoding='utf-8')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/mission/state', qos)
        self.source_pub = self.create_publisher(String, config['topics']['velocity_source'], qos)
        self.drive_fault = None
        self.wait_since = None
        self.wait_mode = 'hold'
        self.wait_healthy_since = None
        self.child_waits = set()
        if config['environment'] == 'real':
            self.create_subscription(
                String, '/jetrover/hardware/drive_status', self.drive_status, qos)
        self.create_subscription(String, '/navigation/state', self.nav, qos)
        self.create_subscription(PoseStamped, '/navigation/home', self.got_home, qos)
        self.create_subscription(String, config['topics']['target_status'], self.detection, 5)
        if self.plan.collection:
            self.bin_target = self.object_target = self.landmark_request = None
            self.collection_landmarks = []
            self.collection_frame = {}
            self.collection_visible = {}
            self.collection_received = None
            self.unavailable = {}
            self.tf = Buffer(node=self)
            self.tf_listener = TransformListener(self.tf, self)
            self.create_subscription(String, '/vision/collection_observations', self.collection_observation, 1)
            self.align_status = self.create_publisher(String, '/vision/collection_target', 1)
            self.landmark_pub = self.create_publisher(PoseStamped, '/navigation/landmark_goal', 1)
        self.nav_clients = {kind: self.create_client(Trigger, '/navigation/' + name) for kind, name in (
            ('start_navigation', 'start_exploration'), ('stop_navigation', 'stop_exploration'), ('return_home', 'return_home'))}
        self.create_service(Trigger, '/mission/start', self.start_cb)
        self.create_service(Trigger, '/mission/stop', self.stop_cb)
        self.create_service(Trigger, '/mission/return_home', self.home_cb)
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.report(
            'INIT', 'Full mission motion enabled' if execute else 'Idle; use execute:=true or /mission/start')

    def report(self, event, detail=''):
        row = dict(wall_time=datetime.now(timezone.utc).isoformat(), event=event,
                   state=self.plan.state, detail=detail,
                   grasp_success='not_automatically_evaluated')
        self.log.write(json.dumps(row) + '\n')
        self.log.flush()
        self.state_pub.publish(String(data=json.dumps(row)))
        self.get_logger().info(f'[{self.plan.state}] {event}: {detail}')

    def apply(self, effects):
        if not effects:
            return
        if self.plan.state in Mission.TERMINAL_STATES:
            self.wait_since = None
            self.wait_healthy_since = None
            self.child_waits.clear()
        if ('spawn_approach' in effects and not self.plan.collection and self.config['environment'] != 'real'
                and not self.valid_target()):
            self.plan.state = 'STARTING_EXPLORATION'
            self.target_window.reset()
            effects = ['hold', 'start_navigation']
            self.report('TARGET_LEFT_WINDOW',
                        'Target left RGB handover window while stopping; resume exploration')
        self.entered = time.monotonic()
        for effect in effects:
            if effect in ('hold', 'navigation_velocity', 'approach_velocity'):
                self.mode = {'hold': 'hold', 'navigation_velocity': 'navigation',
                             'approach_velocity': 'approach'}[effect]
                if self.wait_since is not None:
                    self.wait_mode = self.mode
                    self.mode = 'hold'
                self.source_pub.publish(String(data=self.mode))
            elif effect == 'kill_child':
                self.kill_child()
            elif effect == 'spawn_grasp' and not self.server_ready:
                self.plan.state = 'WAIT_POLICY'
                self.report('POLICY_WAIT', 'Aligned. Waiting for SmolVLA before grasp')
            elif effect.startswith('spawn_'):
                self.spawn(effect[6:])
            elif effect == 'navigate_landmark':
                self.navigate_landmark()
            else:
                self.request(effect)
        self.report('TRANSITION', self.plan.reason)
        if self.plan.state == 'RECOVERY_REQUIRED':
            self.get_logger().error(f'MISSION STOPPED | {self.plan.reason} | no automatic action pending')

    def request(self, kind):
        self.pending_kind = kind
        self.pending_time = time.monotonic()
        # A newer intent supersedes the result, not the remote service call.
        # Wait for that call before sending STOP/RETURN, otherwise a delayed
        # START can restart exploration after the next stage has begun.

    def retry_navigation(self, kind, reason, delay=1.0):
        self.request(kind)
        self.service_retry_at = time.monotonic() + delay
        self.report('SERVICE_RETRY', kind + ': ' + reason)

    def start_cb(self, req, res):
        res.success = self.plan.state == 'IDLE' and not self.drive_fault
        res.message = 'Mission start requested' if res.success else 'Mission already active or failed; restart launch'
        if res.success:
            self.plan.state = 'WAIT_READY'
            self.entered = time.monotonic()
            self.report('START')
        return res

    def stop_cb(self, req, res):
        self.apply(self.plan.fail('Operator stop'))
        res.success = True
        res.message = 'Mission stopped; final velocity held at zero'
        return res

    def home_cb(self, req, res):
        if not self.home:
            res.success, res.message = False, 'HOME not saved'
        elif self.drive_fault or self.plan.state in ('FAILED', 'RECOVERY_REQUIRED'):
            res.success, res.message = False, 'Resolve the fault and restart the mission first'
        elif self.plan.collection and not self.plan.collection_complete:
            res.success, res.message = False, 'Chassis HOME is enabled after the requested objects are deposited'
        elif (self.plan.state in Mission.RETURN_STATES or self.plan.state == 'DONE'
              or (self.plan.state == 'STOPPING_NAVIGATION' and self.plan.stop_purpose == 'home')):
            res.success, res.message = True, 'Return already requested or completed'
        else:
            res.success, res.message = True, 'Stop navigation then return HOME requested'
            self.apply(self.plan.stop('home'))
        return res

    def got_home(self, msg):
        self.home = msg.header.frame_id == self.config['frames']['map']

    def drive_status(self, msg):
        try:
            self.drive_fault = json.loads(msg.data)['fault']
        except (TypeError, ValueError, KeyError):
            return
        transient = {'velocity_command_timeout',
                     'odometry_missing_or_stale', 'watchdog_timer_stalled'}
        if self.drive_fault and self.drive_fault not in transient and self.plan.state not in ('FAILED', 'DONE', 'IDLE', 'RECOVERY_REQUIRED'):
            self.apply(self.plan.fail('Hardware drive stopped: ' + str(self.drive_fault)))
            self.plan.state = 'RECOVERY_REQUIRED'
            self.report('RECOVERY_REQUIRED',
                        'Hardware fault must be resolved before motion is restarted')

    def nav(self, msg):
        if (msg.data == 'IDLE' and self.nav_text != 'IDLE'
                and self.plan.state == 'RECOVERY_REQUIRED'):
            self.get_logger().error(f'Navigation idle. Mission stopped: {self.plan.reason}')
        self.nav_text = msg.data
        if self.wait_since is not None:
            return
        if self.plan.collection and self.plan.state in ('NAVIGATING_OBJECT', 'NAVIGATING_BIN'):
            event, _, key = msg.data.partition(' ')
            if key == str(self.landmark_request):
                if event == 'LANDMARK_ACTIVE':
                    if self.mode != 'navigation':
                        self.apply(['navigation_velocity'])
                    return
                if event in ('LANDMARK_REACHED', 'LANDMARK_FAILED'):
                    ok = event == 'LANDMARK_REACHED'
                    if not ok and self.plan.state == 'NAVIGATING_BIN' and self.config['environment'] == 'isaac':
                        self.apply(['hold', 'navigate_landmark'])
                        return
                    if not ok and self.plan.state == 'NAVIGATING_OBJECT':
                        self.defer_object()
                    self.apply(self.plan.landmark_result(ok))
                    return
        if self.plan.state == 'RETURNING_HOME' and (msg.data in ('HOME_FAILED', 'GOAL_REJECTED') or msg.data.startswith('GOAL_ERROR')):
            self.retry_home(msg.data, delay=2.)
            return
        self.apply(self.plan.navigation(msg.data))

    def retry_home(self, reason, delay=0.):
        self.apply(self.plan.request_home())
        self.service_retry_at = time.monotonic() + delay
        self.report('RETURN_RETRY', reason)

    def detection(self, msg):
        try:
            self.target = json.loads(msg.data)
            self.target_time = time.monotonic()
        except (ValueError, TypeError):
            self.target = None
        if self.plan.collection:
            return
        reason = self.rgb_target_reason()
        ready = self.target_window.update(self.target, reason == 'ok')
        reason = ('accepted' if ready else 'outside_rgb_window_or_confirming') if reason == 'ok' else reason
        bucket = self.plan.state + ':' + reason
        self.target_counts[bucket] = self.target_counts.get(bucket, 0) + 1
        now = time.monotonic()
        if isinstance(self.target, dict) and self.target.get('found') and (ready or now - self.last_target_sample >= 1.):
            self.last_target_sample = now
            self.target_samples.append(dict(wall_time=datetime.now(timezone.utc).isoformat(),
                                            state=self.plan.state, reason=reason, target={k: self.target.get(k) for k in
                                                                                          ('stamp', 'width', 'height', 'box', 'class_name', 'confidence', 'age_sec', 'stale', 'depth_valid', 'base_valid', 'reason')}))
            self.target_samples = self.target_samples[-20:]
        if ready and self.target.get('depth_valid'):
            self.require_depth_reacquire = False
        if ready and not self.require_depth_reacquire and self.wait_since is None and self.plan.state == 'EXPLORING':
            self.report('TARGET_CAPTURE', 'Target meets configured handover conditions')
            self.apply(self.plan.target(True))
            self.flush_target_evidence(force=True)

    def collection_observation(self, msg):
        try:
            data = json.loads(msg.data)
            if data['frame'] != self.config['frames']['map']:
                return
            landmarks = data['landmarks']
            observations = {entry['landmark_id']: entry for entry in data['observations']}
            labels = {entry['id']: entry['label'] for entry in landmarks}
            visible = {}
            for entry in data.get('visible', data['observations']):
                label = entry.get('class_name') or labels.get(entry.get('landmark_id'))
                if label:
                    visible.setdefault(label, entry)
        except (ValueError, TypeError, KeyError):
            return
        self.collection_landmarks = landmarks
        self.collection_frame = observations
        self.collection_visible = visible
        self.collection_received = time.monotonic()
        if self.bin_target is not None:
            self.bin_target = next((row for row in landmarks if row['id'] == self.bin_target['id']), self.bin_target)
        if not self.plan.bin_ready:
            bins = [row for row in landmarks if row['label'] == self.config['trashbox_class']]
            self.bin_target = min(bins, key=lambda row: row['id'], default=None)
            self.plan.bin_ready = self.bin_target is not None
            if self.plan.bin_ready:
                known = {row['label'] for row in self.collection_candidates()}
                self.report('BIN_CONFIRMED', f'{len(known)} uncollected object classes mapped')
        if self.plan.state == 'EXPLORING':
            self.select_collection_target()
        if self.plan.state == 'ALIGNING_BIN' and self.bin_target is not None:
            target = self.bin_observation(data)
        elif self.plan.state == 'APPROACHING' and self.object_target is not None:
            target = self.object_observation(data)
        else:
            return
        self.align_status.publish(String(data=json.dumps(target or dict(
            found=False, reason=data.get('bin_reason', 'no matching live bin measurement')))))

    def bin_observation(self, data):
        key = self.bin_target['id']
        target = self.collection_frame.get(key)
        if self.config['environment'] != 'isaac':
            return target
        if target is None:
            view = data.get('bin_view')
            conflict = bool(view and view.get('landmark_id') not in (None, key))
            if (not view or conflict or view.get('class_name') != self.config['trashbox_class']
                    or not view.get('depth_valid') or not view.get('base_valid')
                    or not self.fresh_collection_target(view, self.collection_received)):
                return dict(found=False, stale=data.get('stale', True), stamp=data.get('stamp'),
                            conflicting_id=conflict, reason=data.get('bin_reason', 'no live bin measurement'))
            target = view
        if target.get('found') and not self.bin_window_entered:
            self.bin_window_entered = self.bin_window.allows_entry(target)
            if not self.bin_window_entered:
                return dict(target, align_only=True)
        return target

    def object_observation(self, data):
        key, label = self.object_target['id'], self.object_target['label']
        target = self.collection_frame.get(key)
        if self.config['environment'] != 'isaac':
            return target
        if target is None:
            live = self.collection_visible.get(label)
            if live is not None and (key is None or live.get('landmark_id') in (None, key)):
                target = live
            elif live is None and not data.get('stale', True):
                target = next((v for v in data.get('depth_tracks', [])
                               if v['class_name'] == label and v['depth_valid']
                               and (key is None or v.get('landmark_id') in (None, key))), None)
        if target is None:
            return dict(found=False, stamp=data.get('stamp'), stale=data.get('stale', True),
                        conflicting_id=label in self.collection_visible)
        if target.get('found') and not self.object_window_entered:
            self.object_window_entered = (target.get('source') != 'depth_track'
                                          and self.target_window.allows_entry(target))
            if not self.object_window_entered:
                return dict(target, align_only=True)
        return target

    def collection_candidates(self):
        remaining = self.plan.remaining_objects if self.plan.requested_objects else OBJECT_NAMES
        now = time.monotonic()
        return [row for row in self.collection_landmarks if row['label'] in remaining
                and now >= max(self.unavailable.get(row['id'], 0.), self.unavailable.get(row['label'], 0.))]

    def robot_map_xy(self):
        frames = self.config['frames']
        try:
            point = self.tf.lookup_transform(frames['map'], frames['base'], Time()).transform.translation
        except TransformException:
            return None
        return (point.x, point.y) if math.isfinite(point.x) and math.isfinite(point.y) else None

    def fresh_collection_target(self, target, now):
        age = target.get('age_sec', math.inf) if target else math.inf
        return (self.collection_received is not None and target is not None
                and target.get('found') is True and target.get('stale') is False
                and isinstance(age, (int, float)) and 0. <= age
                and age + now - self.collection_received <= .5)

    def visible_candidate(self, objects, now):
        remaining = self.plan.remaining_objects if self.plan.requested_objects else OBJECT_NAMES
        available = {row['id']: row for row in objects}
        options = []
        for label, detection in self.collection_visible.items():
            if label not in remaining:
                continue
            key = detection.get('landmark_id')
            if (now < self.unavailable.get(label, 0.) or now < self.unavailable.get(key, 0.)
                    or not self.fresh_collection_target(detection, now)
                    or not self.target_window.allows_entry(detection)):
                continue
            point = detection.get('target_xyz_camera')
            if (not detection.get('depth_valid') or not detection.get('base_valid')
                    or not point or len(point) != 3 or not math.isfinite(point[2]) or point[2] <= 0):
                continue
            options.append((point[2], label, available.get(key) or dict(id=None, label=label)))
        if not options:
            return None
        return min(options, key=lambda option: option[:2])[2]

    def select_collection_target(self):
        if not self.plan.bin_ready or self.wait_since is not None:
            return False
        objects = self.collection_candidates()
        # After a drop, visit a known remaining object even if it is already in view.
        after_drop = self.plan.state == 'WAIT_READY' and self.plan.completed_picks > 0
        now = time.monotonic()
        mapped = True
        if self.config['environment'] == 'isaac' and not (after_drop and objects):
            selected = self.visible_candidate(objects, now)
            if selected is None:
                return False
            mapped = False
        else:
            if not objects:
                return False
            selected = objects[0]
            if len(objects) > 1:
                pose = self.robot_map_xy()
                if pose is None:
                    return True
                selected = min(objects, key=lambda row: (math.dist(pose, row['position'][:2]), row['id']))
            if self.config['environment'] == 'real' and not after_drop:
                detection = self.collection_frame.get(selected['id'])
                if self.target_window.update(detection, self.fresh_collection_target(detection, now)):
                    mapped = False
        effects = self.plan.target(True, mapped=mapped, label=selected['label'])
        if not effects:
            return False
        self.object_target = selected
        self.object_window_entered = not mapped
        target_id = f" #{selected['id']}" if selected['id'] is not None else ''
        self.report('COLLECTION_TARGET', f"{selected['label']}{target_id} via {'Nav2' if mapped else 'camera'}")
        self.apply(effects)
        return True

    def defer_object(self):
        if self.object_target is not None:
            key = self.object_target['label'] if self.config['environment'] == 'isaac' else self.object_target['id']
            if key is None:
                key = self.object_target['label']
            self.unavailable[key] = time.monotonic() + 15.
        self.object_target = None
        self.plan.active_object = None

    def navigate_landmark(self):
        to_bin = self.plan.state == 'NAVIGATING_BIN'
        record = self.bin_target if to_bin else self.object_target
        if record is None:
            self.apply(self.plan.recover('Destination is unavailable'))
            return
        try:
            x, y, angle = landmark_goal(record, self.collection['bin_standoff' if to_bin else 'object_standoff'])
        except ValueError as exc:
            if not to_bin:
                self.defer_object()
                self.apply(self.plan.landmark_result(False))
            else:
                self.apply(self.plan.recover(str(exc)))
            return
        msg = PoseStamped()
        msg.header.frame_id = self.config['frames']['map']
        now = self.get_clock().now().nanoseconds
        self.landmark_request = max(now, (self.landmark_request or 0) + 1)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.landmark_request, 10**9)
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
        self.landmark_pub.publish(msg)
        self.report('LANDMARK_GOAL', f"{record['label']} #{record['id']} at ({x:.2f}, {y:.2f})")

    def flush_target_evidence(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_target_flush < 5.:
            return
        self.last_target_flush = now
        path = Path(self.config['run_dir']) / 'target_handover_evidence.json'
        payload = dict(counts=self.target_counts, samples=self.target_samples,
                       window=dict(horizontal_margin=self.target_window.margin, top_margin=self.target_window.top,
                                   confirm_frames=self.target_window.frames, confirm_seconds=self.target_window.seconds))
        try:
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(payload), encoding='utf-8')
            os.replace(tmp, path)
        except OSError as exc:
            self.get_logger().warning('Target diagnostic write failed (motion unchanged): ' + str(exc))

    def valid_target(self):
        return (not self.require_depth_reacquire and self.target_window.ready and self.raw_valid_target())

    def raw_valid_target(self):
        return self.rgb_target_reason() == 'ok'

    def rgb_target_reason(self):
        t = self.target
        if not isinstance(t, dict):
            return 'invalid_status'
        if self.target_time is None or time.monotonic() - self.target_time > 2.:
            return 'old_status'
        if t.get('found') is not True:
            return 'no_detection'
        if t.get('stale') is not False:
            return 'stale_rgb'
        if t.get('class_name') != self.config['target_class']:
            return 'other_class'
        try:
            age = float(t.get('age_sec', math.inf))
            return 'ok' if math.isfinite(age) and 0 <= age <= .5 else 'invalid_rgb_age'
        except (ValueError, TypeError):
            return 'invalid_rgb_age'

    def health(self):
        c = self.config
        with urllib.request.urlopen(f'http://{c["server_host"]}:{c["port"]}/health', timeout=2) as response:
            info = json.load(response)
        if (info.get('model') != 'smolvla' or info.get('action_shape') != [50, 6]
            or info.get('joint_names') != ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint']
            or info.get('fps') != 30 or info.get('action_semantics') != 'absolute_joint_position_target_rad'
                or Path(info.get('checkpoint', '')).resolve() != Path(c['checkpoint']).resolve()):
            raise ValueError('Model server is not the configured checkpoint/protocol')
        for key, expected in c.get('policy_profile', {}).items():
            if info.get(key) != expected:
                raise ValueError(f'Policy runtime mismatch for {key}: expected {expected}, got {info.get(key)}')
        return True

    def spawn(self, kind):
        if self.child is not None:
            raise RuntimeError('A previous stage process is still owned')
        self.stage_runs[kind] = self.stage_runs.get(kind, 0) + 1
        command = list(self.config['commands'][kind])
        if kind == 'bin_approach':
            self.bin_measured_x = None
            self.bin_window_entered = False
        if kind == 'bin_drop' and self.config.get('bin_uses_front_x', self.config['environment'] == 'isaac'):
            command.extend(['--bin-front-x', str(self.bin_measured_x)])
        if kind in ('carry', 'bin_drop') and self.stage_runs[kind] > 1:
            output = command.index('--output') + 1
            path = Path(command[output])
            command[output] = str(path.with_name(
                f'{path.stem}_{self.stage_runs[kind]:02d}{path.suffix}'))
        if kind == 'grasp' and self.plan.collection:
            label = OBJECT_NAMES[self.object_target['label']]
            command[command.index('--prompt') + 1] = f'Pick up the {label}, return to the home pose, and hold it.'
        self.child_waits.clear()
        self.child_kind = kind
        self.child_marker = False
        if kind in ('approach', 'bin_approach'):
            self.approach_loss = ''
        if kind == 'grasp':
            self.grasp_deadline_ns = self.get_clock().now().nanoseconds + round(self.config['grasp']['seconds'] * 1e9)
        self.report('STAGE_PROCESS', json.dumps(dict(kind=kind, command=command)))
        self.child = subprocess.Popen(command, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace',
                                      bufsize=1, start_new_session=True)
        stream = self.child.stdout
        path = Path(self.config['run_dir']) / (kind + '.log')

        def read():
            next_trace = 0.
            with path.open('a', encoding='utf-8') as log:
                for line in stream:
                    log.write(line)
                    log.flush()
                    if line.startswith('[ALIGN TRACE]'):
                        now = time.monotonic()
                        if now < next_trace:
                            continue
                        next_trace = now + 1.
                        fields = line.split()
                        brief = ' '.join(f for f in fields if f.startswith(
                            ('src=', 'x=', 'depth_mm=', 'err_mm=', 'cmd_vel=', 'odom=')))
                        line = f'[ALIGN] {fields[3]} {brief}'
                    self.lines.put((kind, line.rstrip()))
        self.child_thread = threading.Thread(target=read, daemon=True)
        self.child_thread.start()

    def drain(self):
        # A trial can exit normally with the arm extended. Start travel after the policy's HOME return.
        require_home = self.config['environment'] == 'real' or self.plan.travel_pose
        grasp_marker = '[RETURN HOLD]' if require_home else '[DONE] Trial ended;'
        markers = {'approach': '[APPROACH DONE]', 'bin_approach': '[APPROACH DONE]', 'grasp': grasp_marker,
                   'carry': '[CARRY DONE]', 'bin_drop': '[PLACE DONE]',
                   'approach_pose': '[ARM POSE DONE]',
                   'carry_pose': '[ARM POSE DONE]'}
        while True:
            try:
                kind, line = self.lines.get_nowait()
            except queue.Empty:
                break
            if kind == self.child_kind and markers[kind] in line:
                self.child_marker = True
            if kind == self.child_kind == 'bin_approach' and line.startswith('[BIN FRONT X] '):
                self.bin_measured_x = float(line.split()[-1])
            if kind == self.child_kind and kind in ('approach', 'bin_approach') and line.startswith('[APPROACH LOST] '):
                self.approach_loss = line.removeprefix('[APPROACH LOST] ')
            if kind == self.child_kind:
                for label in ('SYNC', 'POLICY', 'SUBSCRIBER'):
                    if '[' + label + ' WAIT]' in line:
                        self.child_waits.add(label)
                    if '[' + label + ' READY]' in line:
                        self.child_waits.discard(label)
            self.get_logger().info(f'[{kind}] {line}')

    def kill_child(self):
        if self.child is None:
            return
        if self.child.poll() is None:
            os.killpg(self.child.pid, signal.SIGINT)
            try:
                self.child.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGTERM)
                try:
                    self.child.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    os.killpg(self.child.pid, signal.SIGKILL)
                    self.child.wait()
        if self.child_thread:
            self.child_thread.join(timeout=1.)
        self.drain()
        self.child.stdout.close()
        self.child = None
        self.child_kind = None

    def tick(self):
        if self.closing:
            return
        try:
            self.step()
        except Exception as exc:
            self.apply(self.plan.fail(str(exc)))

    def step(self):
        now = time.monotonic()
        self.flush_target_evidence()
        self.source_pub.publish(String(data=self.mode))
        clock = self.get_clock().now().nanoseconds
        if self.last_clock is not None and clock < self.last_clock:
            self.last_clock = clock
            self.apply(self.plan.fail('Clock reset; restart mission'))
            return
        self.last_clock = clock
        self.drain()
        if self.update_drive_recovery(now):
            # Arm processes retain their deadlines while the base is held.
            if self.plan.state in Mission.ARM_STATES:
                self.check_stage_deadline(now)
            return
        if self.finish_stage_process():
            return
        if self.poll_navigation_request(now):
            return
        self.update_readiness(now)
        self.check_stage_deadline(now)

    def update_drive_recovery(self, now):
        """Only a drive fault blocks base motion; vision loss does not block SLAM."""
        active = self.plan.state not in Mission.TERMINAL_STATES
        missing = bool(self.drive_fault) and active
        if missing:
            if self.wait_since is None:
                self.wait_since = now
                self.wait_mode = self.mode
                self.report('INPUT_WAIT', str(self.drive_fault))
            self.wait_healthy_since = None
            self.mode = 'hold'
            self.source_pub.publish(String(data='hold'))
            return True
        if self.wait_since is not None:
            if self.wait_healthy_since is None:
                self.wait_healthy_since = now
            if now - self.wait_healthy_since < 1.:
                return True
            paused = now - self.wait_since
            if self.plan.state not in Mission.ARM_STATES:
                self.entered += paused
            self.pending_time += paused
            self.wait_since = None
            self.wait_healthy_since = None
            self.mode = self.wait_mode
            self.report('INPUT_READY', 'Fresh inputs restored; resume current stage')
            self.nav(String(data=self.nav_text))
        return False

    def finish_stage_process(self):
        if self.child is not None and self.child.poll() is not None:
            if self.child_thread.is_alive():
                return True
            self.drain()
            kind = self.child_kind
            code = self.child.returncode
            marker = self.child_marker
            self.child.stdout.close()
            self.child = None
            self.child_kind = None
            if kind == 'approach_pose' and code == 0 and marker:
                self.target_window.reset()
                self.target = self.target_time = None
                if self.plan.collection:
                    self.collection_received = None
            if kind == 'approach' and code == 0 and self.approach_loss and not marker:
                if self.approach_loss == 'Depth timeout.':
                    self.require_depth_reacquire = True
                self.defer_approach(self.approach_loss)
                return True
            if (kind == 'bin_approach' and code == 0 and not marker and self.approach_loss
                    and self.config['environment'] == 'isaac'):
                self.report('BIN_REACQUIRE', self.approach_loss)
                self.apply(['approach_velocity', 'spawn_bin_approach'])
                return True
            effects = self.plan.child_exit(kind, code, marker)
            if kind == 'bin_drop' and self.plan.state not in ('FAILED', 'RECOVERY_REQUIRED') and code == 0 and marker:
                self.report('COLLECTION_PROGRESS', f'{self.plan.completed_picks}/'
                            f'{max(1, len(self.plan.requested_objects))} drop sequences complete')
                self.object_target = None
                self.target_window.reset()
            self.apply(effects)
            return True
        return False

    def poll_navigation_request(self, now):
        """Keep one outstanding request so late replies cannot reorder stages."""
        if self.pending_kind:
            kind = self.pending_kind
            if now - self.pending_time > self.config['timeouts']['service']:
                self.mode = 'hold'
                self.source_pub.publish(String(data='hold'))
                self.pending_time = now
                self.report('SERVICE_WAIT', kind + \
                            ' response delayed; retain the single outstanding request')
            if self.pending is None and now >= self.service_retry_at and self.nav_clients[kind].service_is_ready():
                self.pending = self.nav_clients[kind].call_async(Trigger.Request())
                self.inflight_kind = kind
            elif self.pending is not None and self.pending.done():
                future = self.pending
                completed_kind = self.inflight_kind
                self.pending = None
                self.inflight_kind = None
                if completed_kind != kind:
                    try:
                        future.result()
                    except Exception as exc:
                        self.report('SUPERSEDED_SERVICE', str(exc))
                    return True
                self.pending_kind = None
                try:
                    result = future.result()
                except Exception as exc:
                    self.retry_navigation(kind, str(exc))
                    return True
                if not result.success:
                    self.retry_navigation(kind, 'Request rejected')
                    return True
                self.apply(self.plan.service(kind, True))
                return True
        return False

    def update_readiness(self, now):
        state = self.plan.state
        if state in Mission.TERMINAL_STATES:
            return
        if not self.server_ready:
            if self.health_future is None and now >= self.next_health:
                self.health_future = self.pool.submit(self.health)
            elif self.health_future is not None and self.health_future.done():
                try:
                    self.server_ready = self.health_future.result()
                except OSError:
                    pass
                except ValueError as exc:
                    self.apply(self.plan.fail(str(exc)))
                    return
                self.health_future = None
                self.next_health = now + 1.
                if self.server_ready:
                    self.report('POLICY_READY', 'SmolVLA checkpoint and runtime verified')
        if state == 'WAIT_POLICY':
            if self.server_ready:
                self.plan.state = 'GRASPING'
                self.apply(['hold', 'spawn_grasp'])
            elif self.config['environment'] != 'isaac' and now - self.entered > self.config['timeouts']['startup']:
                self.apply(self.plan.fail('SmolVLA unavailable before grasp'))
            return
        if state == 'WAIT_READY':
            preparation = self.plan.prepare()
            if preparation:
                self.apply(preparation)
                return
            if self.config['environment'] != 'isaac' and now - self.entered > self.config['timeouts']['startup']:
                self.entered = now
                self.report('STARTUP_WAIT', str(self.last_ready_missing))
            detector_ready = self.target_time is not None and now - \
                self.target_time < self.config['timeouts']['detector']
            if self.plan.collection:
                detector_ready = (detector_ready and self.collection_received is not None
                                  and now - self.collection_received < self.config['timeouts']['detector'])
            needs_policy = self.config['environment'] != 'isaac'
            missing = [name for name, ok in [('HOME', self.home), ('YOLO status', detector_ready),
                                             ('policy server', not needs_policy or self.server_ready)] if not ok]
            if missing != self.last_ready_missing:
                self.last_ready_missing = missing
                if missing:
                    self.report('WAITING_INPUT', ' / '.join(missing))
            if not missing:
                if self.plan.collection and self.select_collection_target():
                    return
                if (self.plan.collection and self.plan.completed_picks and self.plan.bin_ready
                        and self.config['environment'] == 'isaac'
                        and any(row['label'] in self.plan.remaining_objects and
                                max(self.unavailable.get(row['id'], 0.), self.unavailable.get(row['label'], 0.)) > now
                                for row in self.collection_landmarks)):
                    return
                self.apply(self.plan.ready())
        elif state == 'EXPLORING':
            if self.target_time is None or now - self.target_time > self.config['timeouts']['detector']:
                return  # No fresh target: continue lidar-based exploration.
            if not self.plan.collection:
                self.apply(self.plan.target(self.valid_target()))

    def check_stage_deadline(self, now):
        state = self.plan.state
        isaac = self.config['environment'] == 'isaac'
        if state == 'GRASPING' and self.grasp_deadline_ns is not None and not self.child_marker:
            clock_ns = self.last_clock if isaac else self.get_clock().now().nanoseconds
            if clock_ns >= self.grasp_deadline_ns:
                self.grasp_deadline_ns = None
                self.report('GRASP_TIMEOUT', 'Stopping SmolVLA, returning arm to HOME before transport')
                self.apply(self.plan.grasp_timeout())
                return
        if isaac and state != 'STOPPING_NAVIGATION':
            return
        limits = {'STOPPING_NAVIGATION': 'stop', 'APPROACHING': 'approach',
                  'GRASPING': 'grasp', 'CARRYING_HOME': 'carry', 'REQUESTING_HOME': 'service', 'RETURNING_HOME': 'return',
                  'NAVIGATING_OBJECT': 'return', 'NAVIGATING_BIN': 'return', 'ALIGNING_BIN': 'approach', 'DROPPING_IN_BIN': 'place'}
        if 'bin_approach' in self.config['timeouts']:
            limits['ALIGNING_BIN'] = 'bin_approach'
        if state in ('SETTING_APPROACH_POSE', 'SETTING_CARRY_POSE'):
            if now - self.entered > 25.:
                self.apply(self.plan.fail('Arm preset timed out'))
                return
        if self.pending_kind and state in ('STARTING_EXPLORATION', 'STOPPING_NAVIGATION', 'REQUESTING_HOME'):
            return
        if state not in limits:
            return
        timeout = self.config['timeouts'][limits[state]]
        if now - self.entered > timeout:
            if state == 'APPROACHING':
                if not self.child_marker:
                    self.require_depth_reacquire = True
                    self.defer_approach('Approach wall-time limit exceeded')
                elif now - self.entered > timeout + 5.:
                    self.apply(self.plan.fail('Alignment reported completion but the process did not exit'))
            elif state == 'STOPPING_NAVIGATION':
                self.request('stop_navigation')
                self.entered = now
                self.report('STOP_WAIT', 'Waiting for navigation cancellation acknowledgement')
            elif state == 'RETURNING_HOME':
                self.retry_home('Navigation goal timed out')
            else:
                self.apply(self.plan.recover('Stage timed out: ' + state))

    def defer_approach(self, reason):
        self.target_window.reset()
        if self.plan.collection and self.object_target is not None:
            self.report('OBJECT_DEFERRED', self.object_target['label'] + ': ' + reason)
            self.defer_object()
        self.apply(self.plan.approach_lost())

    def close(self):
        self.closing = True
        self.mode = 'hold'
        self.flush_target_evidence(force=True)
        if rclpy.ok():
            self.source_pub.publish(String(data='hold'))
        self.kill_child()
        client = self.nav_clients['stop_navigation']
        if rclpy.ok() and client.service_is_ready():
            client.call_async(Trigger.Request())
        self.pool.shutdown(wait=True, cancel_futures=True)
        if rclpy.ok():
            self.report('SHUTDOWN')
        self.log.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--execute', action='store_true')
    args, ros_args = parser.parse_known_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding='utf-8'))
    rclpy.init(args=ros_args)
    node = Manager(config, args.execute)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
