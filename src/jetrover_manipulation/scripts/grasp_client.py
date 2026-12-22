#!/usr/bin/env python3
"""SmolVLA client with measured feedback, bounded commands and input recovery.

Without --execute, perform one inference without sending arm commands.
"""
import argparse
import base64
from concurrent.futures import Future
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import threading
import time
import urllib.request
import urllib.error
import numpy as np
from PIL import Image as PILImage
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from rosgraph_msgs.msg import Clock
from package_runtime import MODEL_JOINTS as JOINTS, wait_for_policy
from pregrasp_adjust import PreGraspAdjust, PreGraspIncomplete, execute_adjust
from grasp_descent import VerticalDescent, fingertip

INSTRUCTION = "Pick up the red cube, return to the initial arm pose, and hold it."

HOME = np.array([0., -.837, 2.0365, 1.1917, 0.])
MAX_TARGET_SPEED = np.array([.5, 1.3, .9, .7, .7, 1.5])
GRIPPER_MAX = 1.5
GRIP_HOLD_RAD = 0.5
REAL_JOINT1_RAD = float(np.deg2rad((500 - 505) * 240 / 1000))


class ReturnHold:
    """Observe open/away/close/HOME progression, without claiming grasp success."""

    def __init__(self, hold_rad=GRIP_HOLD_RAD, retain_close=False):
        self.retain_close = retain_close
        self.hold_rad = hold_rad
        self.opened = False
        self.away = False
        self.closed = False

    def ready(self, actual, sent):
        open_threshold = GRIPPER_MAX - .10 if self.retain_close else 1.0
        self.opened |= actual[5] >= open_threshold
        self.away |= self.opened and np.max(np.abs(actual[:5] - HOME)) > .25
        self.closed |= self.away and actual[5] <= .65 and (self.retain_close or sent[5] <= .60)
        return (self.closed and np.max(np.abs(actual[:5] - HOME)) <= .08
                and (self.retain_close or np.max(np.abs(sent[:5] - HOME)) <= .08))

    def control_target(self, target):
        controlled = target.copy()
        if self.retain_close:
            controlled[5] = max(controlled[5], self.hold_rad) if self.away else GRIPPER_MAX
            if self.closed:
                controlled[5] = self.hold_rad
        return controlled


class RealGraspMotion:
    """Coordinate gripper closing with lift on real hardware."""

    CLOSE_HEIGHT_M = .040

    def __init__(self):
        self.reset()

    def reset(self):
        self.closing_frames = 0
        self.close_height_reached = False
        self.close_arm_pose = None
        self.close_since_ns = None
        self.lift_released = False

    def can_close(self, actual, grip_target):
        if grip_target < GRIPPER_MAX - .10 and fingertip(actual)[1] <= self.CLOSE_HEIGHT_M:
            self.close_height_reached = True
        return self.close_height_reached

    def assist_ready(self, grip_target, measured_grip, sent_grip):
        self.closing_frames = self.closing_frames + 1 if grip_target <= .65 else 0
        return self.closing_frames >= 6 and .65 < measured_grip <= .80 and sent_grip <= .70

    def hold_while_closing(self, target, actual, sent, now_ns):
        if self.lift_released:
            return target
        if self.close_arm_pose is None:
            if (not .65 < actual[5] <= 1.25 or max(target[5], sent[5]) > 1.15
                    or fingertip(target)[1] <= fingertip(sent)[1] + .002):
                return target
            self.close_arm_pose = actual[:4].copy()
        if sent[5] > .55:
            self.close_since_ns = None
        elif self.close_since_ns is None:
            self.close_since_ns = now_ns
        # A held cube can stop the gripper above the empty-close threshold.
        settled_close = (self.close_since_ns is not None and actual[5] <= .70
                         and now_ns - self.close_since_ns >= 450_000_000)
        if actual[5] <= .65 or settled_close:
            self.close_arm_pose = None
            self.lift_released = True
            return target
        held = target.copy()
        held[:4] = self.close_arm_pose
        held[5] = min(target[5], sent[5])
        return held


def hold_returned_pose(node, last, actual, stamp, record, hold_rad):
    # Freeze the observed arm pose and keep the gripper closing target.
    hold = actual.copy()
    real = getattr(node, 'environment', 'isaac') == 'real'
    if real:
        hold[0] = REAL_JOINT1_RAD
        hold[4] = HOME[4]
    hold[5] = hold_rad
    record({'event': 'return_hold', 'sim_ns': stamp, 'actual': actual.tolist(),
            'hold_target': hold.tolist(), 'object_success_verified': False})
    if real:
        node.command(hold, stamp)
    print(f'[RETURN HOLD] HOME return detected; inference stopped; gripper target={hold_rad:g} rad.', flush=True)
    if real:
        return hold
    start = tick = stamp
    while True:
        _, actual, now = node.snapshot()
        if now - tick < 1e9 / 30:
            time.sleep(.002)
            continue
        last = limit_target(hold, last, min((now - tick) / 1e9, .05))
        tick = now
        node.command(last, now)
        record({'event': 'hold_command', 'sim_ns': now,
               'actual': actual.tolist(), 'sent': last.tolist()})
        if now - start >= 1e9 and np.max(np.abs(last - hold)) < 1e-6:
            return last


class PolicyRecovered(RuntimeError):
    """Transport restored; reobserve instead of using an old request's trajectory."""


class ObservationPending(RuntimeError):
    """A transient input gap; reset/nonfinite-state errors must not be retried."""


def wait_for_arm_subscriber(publisher, timeout=10.):
    deadline = time.monotonic() + timeout if timeout is not None else float("inf")
    announced = False
    while publisher.get_subscription_count() == 0:
        if not announced:
            print('[ARM WAIT] Waiting for /arm_joint_commands subscriber.', flush=True)
            announced = True
        if time.monotonic() >= deadline:
            raise RuntimeError(
                'No arm command subscriber after waiting 10 seconds; check Isaac arm command graph')
        time.sleep(.05)
    print('[ARM READY] /arm_joint_commands subscriber connected.', flush=True)


def limit_target(target, previous, dt):
    bounded = np.clip(target, [-2.08] * 5 + [0.], [2.08] * 5 + [GRIPPER_MAX])
    rates = MAX_TARGET_SPEED * min(dt, .05)
    return previous + np.clip(bounded - previous, -rates, rates)


class Bridge(Node):
    def __init__(self, args):
        super().__init__('smolvla_live_grasp')
        self.environment = getattr(args, 'environment', 'isaac')
        self.ros_joint_names = list(args.joint_names)
        self.model_names = dict(zip(self.ros_joint_names, JOINTS))
        self.lock = threading.Lock()
        self.rgb = None
        self.positions = {}
        self.received = {}
        self.clock_ns = None
        self.clock_wall = 0.
        self.reset = False
        self.image_wall = 0.
        self.image_ns = 0
        self.joint_stamps = {}
        self.sync_timeout = 10.
        self.recovery_id = 0
        self.paused_seconds = 0.
        self.pub = self.create_publisher(JointState, args.command_topic, 10)
        self.subs = [self.create_subscription(Image, args.image_topic, self.image, qos_profile_sensor_data),
                     self.create_subscription(JointState, args.joint_topic,
                                              self.joints, qos_profile_sensor_data),
                     self.create_subscription(Clock, args.clock_topic, self.clock, qos_profile_sensor_data)]

    def image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        if msg.height <= 0 or msg.width <= 0 or msg.step < msg.width * 3:
            return
        if self.environment == 'isaac' and (msg.height != 360 or msg.width != 640):
            return
        if len(msg.data) != msg.height * msg.step:
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[
            :, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        if (msg.height, msg.width) != (360, 640):
            rgb = np.asarray(PILImage.fromarray(rgb).resize(
                (640, 360), PILImage.Resampling.BILINEAR))
        with self.lock:
            self.rgb = rgb.copy()
            self.image_wall = time.monotonic()
            self.image_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def joints(self, msg):
        with self.lock:
            for name, value in zip(msg.name, msg.position):
                name = self.model_names.get(name)
                if name is None:
                    continue
                self.positions[name] = value
                self.received[name] = time.monotonic()
                self.joint_stamps[name] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def clock(self, msg):
        stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
        with self.lock:
            if self.clock_ns is not None and stamp < self.clock_ns:
                self.reset = True
            if stamp != self.clock_ns:
                self.clock_wall = time.monotonic()
            self.clock_ns = stamp

    def snapshot(self):
        began = time.monotonic()
        waiting = False
        while True:
            try:
                result = self._snapshot()
                if waiting:
                    self.paused_seconds += time.monotonic() - began
                    if self.environment == 'real':
                        print('[SYNC READY] Fresh input, re-inferring.', flush=True)
                return result
            except ObservationPending as exc:
                if not waiting:
                    self.recovery_id += 1
                    waiting = True
                    if self.environment == 'real':
                        print(f'[SYNC WAIT] {exc}', flush=True)
                time.sleep(.01)

    def _snapshot(self):
        with self.lock:
            now = time.monotonic()
            if self.reset:
                raise RuntimeError('Simulation reset; restart trial')
            if self.rgb is None or self.clock_ns is None or now - self.clock_wall > 2 or now - self.image_wall > 2:
                raise ObservationPending('Fresh RGB and advancing clock required')
            joint_max_age = 1.0 if self.environment == 'real' else 2.0
            if any(now - self.received.get(j, 0) > joint_max_age for j in JOINTS):
                raise ObservationPending('Joint states stale')
            if self.environment == 'real':
                stamps = [self.image_ns, *[self.joint_stamps[j] for j in JOINTS]]
                if max(stamps) - min(stamps) > 1_250_000_000:
                    raise ObservationPending('RGB/joint timestamps differ by over 1.25s')
            q = np.array([self.positions[j] for j in JOINTS])
            if not np.isfinite(q).all():
                raise RuntimeError('Nonfinite joints')
            return self.rgb.copy(), q, self.clock_ns

    def command(self, q, stamp):
        msg = JointState()
        msg.name = self.ros_joint_names
        msg.position = [float(x) for x in q]
        msg.header.stamp.sec = int(stamp // 10**9)
        msg.header.stamp.nanosec = int(stamp % 10**9)
        self.pub.publish(msg)


def predict(args, image_dir, iteration, rgb, q):
    buf = io.BytesIO()
    PILImage.fromarray(rgb).save(buf, format='PNG', compress_level=1)
    image_path = image_dir / f'{iteration:04d}_{time.monotonic_ns()}.png'
    image_path.write_bytes(buf.getvalue())
    request = json.dumps({'image': base64.b64encode(buf.getvalue()).decode(), 'state': q.tolist(),
                          'prompt': args.prompt, 'seed': (args.seed + iteration) % 2**32}).encode()
    request_start = time.monotonic()
    waiting = False
    while True:
        try:
            with urllib.request.urlopen(urllib.request.Request(f'http://{args.server_host}:{args.port}', data=request,
                                                               headers={'Content-Type': 'application/json'}), timeout=30) as response:
                reply = json.load(response)
                if reply.get('prompt') != args.prompt:
                    raise RuntimeError(
                        'Policy prompt mismatch; update and restart the model server')
                if any(reply.get(key) != value for key, value in getattr(args, 'server_info', {}).items()):
                    raise RuntimeError('Prediction metadata differs from the loaded policy')
                actions = np.asarray(reply['actions'], dtype=float)
            break
        except (urllib.error.URLError, TimeoutError, ConnectionError, OSError) as exc:
            retryable = not isinstance(exc, urllib.error.HTTPError) or exc.code in (502, 503, 504)
            if not retryable:
                raise
            if not waiting:
                print('[POLICY WAIT] Model server temporarily unavailable; awaiting recovery.', flush=True)
            waiting = True
            if args.stop_event.wait(1.):
                raise RuntimeError('Policy request cancelled') from exc
    if waiting:
        print('[POLICY READY] Connection restored; request a new observation.', flush=True)
        raise PolicyRecovered()
    if actions.shape != (50, 6) or not np.isfinite(actions).all():
        raise RuntimeError('Invalid action chunk')
    return actions, image_path, float(reply.get('inference_wall_s', time.monotonic() - request_start))


class Prefetch:
    def __init__(self, args, image_dir, index, epoch, executed, rgb, state, stamp):
        self.index, self.epoch, self.executed = index, epoch, executed
        self.state, self.stamp = state, stamp
        self.valid = True
        self.future = Future()

        def run():
            try:
                self.future.set_result(predict(args, image_dir, index, rgb, state))
            except Exception as exc:
                self.future.set_exception(exc)

        threading.Thread(target=run, daemon=True).start()


def parse_arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--environment', choices=['isaac', 'real'], default='isaac')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--async', dest='async_inference', action='store_true',
                   help='Prefetch the next SmolVLA chunk while executing the current one')
    p.add_argument('--hold-after-return', action='store_true',
                   help='After observed open/close and HOME return, stop inference and hold the gripper closed')
    p.add_argument('--pregrasp-adjust', action='store_true',
                   help='Isaac only: move -6mm X/-5mm Z once before closing')
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--port', type=int, default=8096)
    p.add_argument('--server-host', default='127.0.0.1')
    p.add_argument('--server-timeout', type=float, default=180.)
    p.add_argument('--expected-checkpoint', type=Path)
    p.add_argument('--image-topic', default='/camera/color/image_raw')
    p.add_argument('--joint-topic', default='/joint_states')
    p.add_argument('--clock-topic', default='/clock')
    p.add_argument('--command-topic', default='/arm_joint_commands')
    p.add_argument('--joint-names', nargs=6, default=JOINTS.copy())
    p.add_argument('--gripper-max', type=float, default=1.5)
    p.add_argument('--prompt', default=INSTRUCTION, help='Language instruction sent to the policy')
    p.add_argument('--seconds', type=float, default=60.)
    p.add_argument('--chunk-steps', type=int, default=10,
                   help='Targets executed at 30Hz before observing again (1-50)')
    p.add_argument('--output', type=Path, default=Path.home() / '.ros/jetrover_manipulation/live')
    p.add_argument('--sync-timeout', type=float, default=10.,
                   help='Legacy argument retained for existing launch files')
    args = p.parse_args()
    if args.pregrasp_adjust and args.environment != 'isaac':
        p.error('pregrasp-adjust uses Isaac USD kinematics only')
    if args.pregrasp_adjust and not args.hold_after_return:
        p.error('pregrasp-adjust requires hold-after-return')
    args.prompt = args.prompt.strip()
    if not args.prompt:
        p.error('prompt must not be empty')
    if args.seed < 0 or args.seed > 2**31 - 1:
        p.error('seed must be in [0, 2**31-1]')
    if not 0 < args.seconds <= 120:
        p.error('seconds must be in (0,120]')
    if not 1 <= args.chunk_steps <= 50:
        p.error('chunk-steps must be in [1,50]')
    if not np.isfinite(args.sync_timeout) or not 0 < args.sync_timeout <= 30:
        p.error('sync-timeout must be in (0,30]')
    if not np.isfinite(args.server_timeout) or not 0 < args.server_timeout <= 600:
        p.error('server-timeout must be in (0,600]')
    if len(set(args.joint_names)) != 6:
        p.error('joint-names must be unique in model vector order')
    if not np.isfinite(args.gripper_max) or not 0 < args.gripper_max <= 1.5:
        p.error('gripper-max must be in (0,1.5]')
    return args


def main():
    global GRIPPER_MAX
    args = parse_arguments()
    args.stop_event = threading.Event()
    GRIPPER_MAX = args.gripper_max
    hold_rad = GRIP_HOLD_RAD
    print(f'[CONTROL] {args.environment} | return grip {hold_rad:g} rad; pregrasp_adjust={args.pregrasp_adjust}', flush=True)
    continuous = args.execute and args.environment == 'isaac' and args.hold_after_return
    server_info = wait_for_policy(args.server_host, args.port,
                                  float('inf') if continuous else args.server_timeout, args.expected_checkpoint)
    print('[MODEL] ' + server_info['checkpoint'], flush=True)
    args.server_info = server_info
    run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    args.output.mkdir(parents=True, exist_ok=True)
    args.output = args.output / ('trial_' + run_id + '.jsonl')
    image_dir = args.output.parent / (args.output.stem + '_images')
    image_dir.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = Bridge(args)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    node.sync_timeout = args.sync_timeout
    last = None
    started = False
    completed = False
    return_hold = ReturnHold(hold_rad, retain_close=args.environment == "real")
    real_motion = RealGraspMotion() if args.environment == 'real' and args.hold_after_return else None
    descent = VerticalDescent() if real_motion else None
    returned = False
    pregrasp = PreGraspAdjust()
    try:
        rgb, q, stamp = node.snapshot()
        if args.execute:
            if continuous:
                wait_for_arm_subscriber(node.pub, timeout=None)
            else:
                wait_for_arm_subscriber(node.pub)
            rgb, q, stamp = node.snapshot()
        last = q.copy()
        start = stamp
        wall_start = time.monotonic()
        iteration = 0
        executed = 0
        pending = None
        prefetch_remaining = args.chunk_steps // 4 if args.execute and args.async_inference else 0
        tracking_since = None
        pause_start = getattr(node, 'paused_seconds', 0.)
        policy_pause = 0.

        def time_remaining(stamp):
            if continuous:
                return True
            paused = getattr(node, 'paused_seconds', 0.) - pause_start + policy_pause
            return (stamp - start) / 1e9 - paused < args.seconds and time.monotonic() - wall_start - paused < 600.

        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as log:
            def record(data):
                log.write(json.dumps({'run_id': run_id, **data}) + '\n')
                log.flush()
            record({'event': 'start', 'execute': args.execute, 'joint_names': JOINTS,
                    'prompt': args.prompt, 'seed': args.seed, 'server': server_info,
                    'initial_state': q.tolist(), 'max_target_speed_rad_s': MAX_TARGET_SPEED.tolist(),
                    'ros_joint_names': node.ros_joint_names, 'gripper_max_rad': GRIPPER_MAX,
                    'topics': dict(image=args.image_topic, joints=args.joint_topic, clock=args.clock_topic, command=args.command_topic),
                    'chunk_steps': args.chunk_steps, 'prefetch_remaining': prefetch_remaining, 'sync_timeout_s': args.sync_timeout,
                    'hold_after_return': args.hold_after_return, 'pregrasp_adjust': args.pregrasp_adjust,
                    'image_dir': str(image_dir)})
            print(f'[LOG] {args.output}\n[IMAGES] {image_dir}', flush=True)
            print(f'[PROMPT] {args.prompt}', flush=True)
            if prefetch_remaining:
                print(f'[ASYNC] chunk={args.chunk_steps} | prefetch_remaining={prefetch_remaining} | overlap=executed_steps', flush=True)
            if abs(q[-1]) > .05:
                print(f'[WARN] Initial gripper={q[-1]:.4f}; recorded demos started at 0.0 rad.', flush=True)
            while True:
                observation_epoch = node.recovery_id
                rgb, q, stamp = node.snapshot()
                if node.recovery_id != observation_epoch:
                    last = q.copy()
                    tracking_since = None
                    if real_motion:
                        real_motion.reset()
                        descent.reset()
                    observation_epoch = node.recovery_id
                if not time_remaining(stamp):
                    break
                wait_start = time.monotonic()
                skipped = 0
                try:
                    if pending is None:
                        request_index = iteration
                        iteration += 1
                        actions, image_path, latency = predict(args, image_dir, request_index, rgb, q)
                    else:
                        request, pending = pending, None
                        while not request.future.done() and time_remaining(stamp):
                            time.sleep(.005)
                            _, q, stamp = node.snapshot()
                        if not time_remaining(stamp):
                            break
                        if not request.valid or request.epoch != node.recovery_id:
                            if node.recovery_id != observation_epoch:
                                last = q.copy()
                                tracking_since = None
                                if real_motion:
                                    real_motion.reset()
                                    descent.reset()
                            record({'event': 'discard_prediction', 'reason': 'prefetch_invalidated'})
                            continue
                        actions, image_path, latency = request.future.result()
                        request_index, q, stamp = request.index, request.state, request.stamp
                        skipped = executed - request.executed
                except PolicyRecovered:
                    policy_pause += time.monotonic() - wait_start
                    continue
                blocked_wait = time.monotonic() - wait_start
                _, current, now = node.snapshot()
                if node.recovery_id != observation_epoch:
                    last = current.copy()
                    if real_motion:
                        real_motion.reset()
                        descent.reset()
                    tracking_since = None
                    record({'event': 'discard_prediction', 'reason': 'input_recovered_during_inference'})
                    continue
                record({'event': 'prediction', 'iteration': request_index, 'execute': args.execute, 'sim_ns': stamp,
                        'first_action_index': skipped, 'blocked_wait_s': blocked_wait, 'state': q.tolist(), 'state_after_inference': current.tolist(),
                        'inference_wall_s': latency, 'inference_sim_s': (now - stamp) / 1e9,
                        'image': str(image_path), 'predicted': actions.tolist()})
                print(f'[PREDICT] {request_index} | compute={latency:.3f}s wait={blocked_wait:.3f}s'
                      f' | first={actions[0].round(4).tolist()} | last={actions[args.chunk_steps - 1].round(4).tolist()}', flush=True)
                if np.max(np.abs(current - q)) > .1:
                    # The arm can still converge to the last published target
                    # while synchronous inference runs. Observation delta alone
                    # is not a tracking failure; compare against last below.
                    record({'event': 'inference_motion', 'delta_rad': (current - q).tolist(),
                            'last_sent': last.tolist(),
                            'tracking_error_rad': (current[:5] - last[:5]).tolist()})
                if not args.execute:
                    print('[CHECK PASS] Live RGB/state inference. No commands sent.', flush=True)
                    break
                tick = now
                next_tick = now + round(1e9 / 30)
                for action_index in range(skipped, args.chunk_steps):
                    target = actions[action_index]
                    recovered = False
                    while True:
                        live_rgb, current, now = node.snapshot()
                        if node.recovery_id != observation_epoch:
                            recovered = True
                            break
                        if now >= next_tick:
                            break
                        time.sleep(.002)
                    if recovered:
                        last = current.copy()
                        if real_motion:
                            real_motion.reset()
                            descent.reset()
                        tracking_since = None
                        record({'event': 'cancel_chunk', 'reason': 'input_recovered', 'iteration': request_index,
                                'action_index': action_index})
                        break
                    if not time_remaining(now):
                        break
                    if (continuous or prefetch_remaining) and not node.pub.get_subscription_count():
                        if continuous:
                            wait_for_arm_subscriber(node.pub, timeout=None)
                            _, last, _ = node.snapshot()
                            if pending is not None:
                                pending.valid = False
                            tracking_since = None
                            break
                        raise RuntimeError('Lost arm command subscriber')
                    dt = min((now - tick) / 1e9, .05)
                    tick = now
                    next_tick += round(1e9 / 30)
                    if next_tick <= now:
                        next_tick = now + round(1e9 / 30)
                    error = current[:5] - last[:5]
                    worst = int(np.argmax(np.abs(error)))
                    tracking_since = (now if tracking_since is None else tracking_since) if abs(
                        error[worst]) > .3 else None
                    if tracking_since is not None and now - tracking_since >= 1_000_000_000:
                        if continuous:
                            if pending is not None:
                                pending.valid = False
                            last = current.copy()
                            tracking_since = None
                            record({'event': 'reobserve', 'reason': 'arm_tracking'})
                            break
                        record({'event': 'error', 'reason': 'tracking', 'joint': JOINTS[worst],
                                'actual': current.tolist(), 'last_sent': last.tolist(), 'error_rad': error.tolist()})
                        raise RuntimeError(f'Arm tracking: {JOINTS[worst]} actual={current[worst]:.6f}, '
                                           f'command={last[worst]:.6f}, error={error[worst]:+.6f} rad >0.30 for 1 sim second')
                    close_allowed = (not real_motion or return_hold.closed
                                     or real_motion.can_close(current, target[5]))
                    if (real_motion and close_allowed and return_hold.away and not return_hold.closed
                            and real_motion.assist_ready(target[5], current[5], last[5])):
                        return_hold.closed = True
                        record({'event': 'assisted_grip_hold', 'sim_ns': now,
                                'measured_grip_rad': float(current[5]),
                                'hold_gripper_rad': hold_rad, 'object_success_verified': False})
                        print('[ASSIST CLOSE] Holding the closing target while the policy continues.', flush=True)
                    if args.pregrasp_adjust and pregrasp.trigger(current, last, target):
                        pregrasp.used = True
                        opened = current.copy()
                        opened[5] = 1.5
                        try:
                            corrected, detail = pregrasp.plan(opened)
                        except ValueError as exc:
                            pregrasp.bias[:] = 0.
                            record({'event': 'pregrasp_skipped', 'reason': str(exc)})
                            print(f'[PREGRASP SKIP] {exc}; continue original policy.', flush=True)
                        else:
                            if pending is not None:
                                pending.valid = False
                            record({'event': 'pregrasp_adjust', 'actual': current.tolist(), **detail})
                            print('[PREGRASP] Open -> X -6mm / Z -5mm -> close 0.5 rad.', flush=True)
                            try:
                                last = execute_adjust(node, last, opened,
                                                      corrected, limit_target, record)
                            except PreGraspIncomplete as exc:
                                last = exc.last_target
                                pregrasp.bias[:] = 0.
                                tracking_since = None
                                record({'event': 'pregrasp_retry', 'reason': str(exc)})
                                break
                            tracking_since = None
                            return_hold.opened = return_hold.away = return_hold.closed = True
                            # Observe again; never execute the stale pre-correction chunk.
                            break
                    if args.hold_after_return and return_hold.ready(current, last):
                        last = hold_returned_pose(node, last, current, now, record, hold_rad)
                        returned = True
                        break
                    adjusted = pregrasp.corrected_target(target) if args.pregrasp_adjust else target
                    controlled = return_hold.control_target(
                        adjusted) if args.hold_after_return else adjusted
                    if args.environment == 'real':
                        controlled = controlled.copy()
                        controlled[0] = REAL_JOINT1_RAD
                        # Keep the real gripper roll at its calibrated home angle.
                        controlled[4] = HOME[4]
                    if not close_allowed:
                        controlled[5] = GRIPPER_MAX
                    if descent and return_hold.away and not return_hold.closed:
                        controlled = descent.correct(controlled, current, last)
                    if real_motion and return_hold.away:
                        was_held = real_motion.close_arm_pose is not None
                        controlled = real_motion.hold_while_closing(controlled, current, last, now)
                        is_held = real_motion.close_arm_pose is not None
                        if is_held != was_held:
                            event = 'close_wait_start' if is_held else 'close_wait_done'
                            record({'event': event, 'sim_ns': now, 'actual': current.tolist()})
                            print('[CLOSE WAIT] Holding the arm while the gripper closes.' if is_held
                                  else '[CLOSE READY] Resuming model arm motion.', flush=True)
                    last = limit_target(controlled, last, dt)
                    if prefetch_remaining and args.chunk_steps - action_index == prefetch_remaining:
                        pending = Prefetch(args, image_dir, iteration, observation_epoch, executed, live_rgb, current, now)
                        iteration += 1
                    node.command(last, now)
                    executed += 1
                    started = True
                    record({'event': 'command', 'iteration': request_index, 'action_index': action_index,
                            'sim_ns': now, 'dt_s': dt, 'actual': current.tolist(), 'target': target.tolist(),
                            'controlled_target': controlled.tolist(),
                            'sent': last.tolist(), 'target_modified_rad': (last - target).tolist()})
                if returned:
                    break
            record({'event': 'end', 'execute': args.execute, 'predictions': iteration,
                    'return_hold': returned})
        if args.execute and args.environment == 'real' and args.hold_after_return and not returned:
            phase = ('arm did not return HOME' if return_hold.closed else
                     'gripper closure not confirmed' if return_hold.away else
                     'open/departure sequence not observed')
            raise RuntimeError('Grasp time limit: ' + phase)
        completed = True
        print('[DONE] Trial ended; grasp success NOT established.' if args.execute
              else '[DONE] Inference check only; no motion trial performed.', flush=True)
    finally:
        args.stop_event.set()
        if started and not (completed and returned and args.environment == 'real'):
            try:
                _, current, stamp = getattr(node, '_snapshot', node.snapshot)()
                # Normal completion retains all six final policy targets while
                # the base returns. On error, stop arm motion at measured pose.
                if completed:
                    current = last.copy()
                else:
                    current[-1] = last[-1]
                node.command(current, stamp)
            except RuntimeError:
                pass
        rclpy.shutdown()
        thread.join(timeout=2)
        node.destroy_node()


if __name__ == '__main__':
    main()
