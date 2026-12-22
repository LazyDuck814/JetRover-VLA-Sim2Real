#!/usr/bin/env python3
"""Execute a calibrated release trajectory with joint feedback."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
import yaml
from package_runtime import MODEL_JOINTS as JOINTS
from place_geometry import FloorGuard
from place_plan import BIN_REACH, BIN_LOWER, ease, home_angles, segments


def fit_real_bin(config, front_x):
    from grasp_descent import SHOULDER_Z_M, solve_wrist, tool_offset

    x = front_x + config['inset_m']
    top, bottom = config['above_bin_z'], config['release_z_m']
    if not (0 < front_x <= config['bin_distance'] and config['inset_m'] > 0
            and 0 < config['rim_height_m'] < bottom < top):
        raise ValueError('Invalid hardware bin position or rim clearance')
    pitch = config['pitch_rad']
    ox, oz = tool_offset(pitch, 0.)
    vertical = []
    for u in np.linspace(0., 1., 7):
        z = top + (bottom - top) * ease(u)
        angles = solve_wrist(x - config['shoulder_x_m'] - ox, z - SHOULDER_Z_M - oz, pitch)
        if angles is None:
            raise ValueError('Bin release is outside arm reach')
        vertical.append([0., *angles.tolist(), 0.])
    start, home = np.array(vertical[0]), np.array(config['travel_rad'])
    config['return_knots_rad'] = [(start + (home - start) * ease(u)).tolist() for u in np.linspace(0., 1., 7)]
    config['vertical_knots_rad'] = vertical
    config['release_position_m'] = [x, 0., bottom]
    config['bin_front_x'] = front_x
    print(f'[BIN RELEASE] base front={front_x:.4f} m | x={x:.4f} m | z={top:.3f}->{bottom:.3f}', flush=True)


def fit_bin_reach(config, front_x):
    """Keep the pad center at constant X during vertical travel."""
    x = front_x + .052
    top, bottom = config['above_bin_z'], config['release_position_m'][2]
    home = np.array(config['return_knots_rad'][-1])
    q = np.r_[config['return_knots_rad'][0], config['hold_rad']]
    guard = FloorGuard()

    def features(joints):
        pose = guard.gripper_pose(joints)
        pad = pose @ np.array([-.001, 0., .098, 1.])
        return np.array([pad[0] - guard.base[0, 3], pad[2], .1 * pose[0, 2]])

    vertical = []
    for u in np.linspace(0., 1., 7):
        goal = [x, top + (bottom - top) * ease(u), .05]  # 30 degrees from vertical
        for _ in range(16):
            pos = features(q)
            if np.linalg.norm(goal - pos) < 1e-6:
                break
            jac = np.column_stack([(features(q + d * 1e-5) - pos) / 1e-5 for d in np.eye(6)[1:4]])
            q[1:4] += np.clip(np.linalg.lstsq(jac, goal - pos, rcond=None)[0], -.15, .15)
        vertical.append(q[:5].copy())
    config['return_knots_rad'] = [(vertical[0] + (home - vertical[0]) * ease(u)).tolist()
                                  for u in np.linspace(0., 1., 7)]
    config['vertical_knots_rad'] = np.asarray(vertical).tolist()
    config['release_position_m'] = [x, 0., bottom]
    config['bin_front_x'] = front_x
    print(f'[BIN RELEASE] front={front_x:.4f} m | gripper_x={x:.4f} m | z={top:.3f}->{bottom:.3f}', flush=True)


def placement_guard(config):
    opening = None
    if config.get('bin_drop') and config['environment'] == 'isaac':
        # Reserve 12 mm for lateral alignment error.
        opening = (config['release_position_m'][0], config['rim_height_m'], .050, .051 - .012)
    return FloorGuard(minimum=config['minimum_floor_clearance_m'], opening=opening)


def audit(config, actual=None, *, check_floor=True):
    if config.get('bin_drop') and config['environment'] == 'isaac' and 'vertical_knots_rad' not in config:
        fit_bin_reach(config, config['bin_distance'])
    home = list(home_angles(config)) + [.45] if actual is None else actual
    guard = placement_guard(config) if check_floor else None
    minimum = float('inf')
    previous = None
    for name, duration, sample in segments(config, home):
        if not np.isfinite(duration) or duration <= 0:
            raise ValueError('Invalid placement duration')
        first = sample(0.)
        if previous is not None:
            np.testing.assert_allclose(first, previous, atol=1e-10)
        for u in np.linspace(0, 1, 61 if config.get('vertical_knots_rad') else 201):
            q = sample(float(u))
            if not np.isfinite(q).all() or np.max(np.abs(q[:5])) > 2.08:
                raise ValueError('Placement joint range')
            if guard is not None:
                clearance, _ = guard.clearance(q)
                minimum = min(minimum, clearance)
                if clearance < guard.minimum:
                    raise ValueError(f'Placement clearance too small during {name}: {clearance:.5f} m')
        previous = sample(1.)
    if guard is None:
        return dict(status='arm_trajectory_limits_pass', physical_release_tested=False)
    report = dict(status='nominal_geometry_pass', minimum_floor_clearance_m=minimum,
                  release_position_m=config['release_position_m'], physical_release_tested=False)
    if 'vertical_knots_rad' in config:
        release = guard.pad_center([*config['vertical_knots_rad'][-1], config['hold_rad']])
        report['estimated_pad_center_m'] = release.tolist()
        report['minimum_rim_or_floor_clearance_m'] = report.pop('minimum_floor_clearance_m')
        if not np.allclose(
                release, config['release_position_m'], atol=.002):
            raise ValueError('Bin trajectory does not match the rim height or release point')
    return report


def execute(config, log):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    sim = config['environment'] == 'isaac'
    direct_drop = sim and config.get('bin_drop')

    class Arm(Node):
        def __init__(self):
            super().__init__('jetrover_place')
            self.values = {}
            self.received = {}
            self.stamp = None
            self.clock_wall = 0.
            self.reset = False
            self.names = config['ros_joint_names']
            self.mapping = dict(zip(self.names, JOINTS))
            self.pub = self.create_publisher(JointState, config['command_topic'], 10)
            self.create_subscription(
                JointState, config['joint_topic'], self.joints, qos_profile_sensor_data)
            self.create_subscription(
                Clock, config['clock_topic'], self.clock, qos_profile_sensor_data)

        def joints(self, msg):
            for name, value in zip(msg.name, msg.position):
                name = self.mapping.get(name)
                if name is not None:
                    self.values[name] = value
                    self.received[name] = time.monotonic()

        def clock(self, msg):
            stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
            if self.stamp is not None and stamp < self.stamp:
                self.reset = True
            if self.stamp != stamp:
                self.clock_wall = time.monotonic()
            self.stamp = stamp

        def state(self):
            if self.reset:
                raise RuntimeError('Simulation reset during placement')
            now = time.monotonic()
            if (self.stamp is None or now - self.clock_wall > 2
                    or any(j not in self.received or now - self.received[j] > 2 for j in JOINTS)):
                if sim:
                    return None
                raise RuntimeError('Placement needs fresh joints and advancing clock')
            q = np.array([self.values[j] for j in JOINTS])
            if not np.isfinite(q).all():
                raise RuntimeError('Nonfinite placement joints')
            return q

        def send(self, q):
            msg = JointState()
            msg.name = self.names
            msg.position = [float(v) for v in q]
            msg.header.stamp.sec = int(self.stamp // 10**9)
            msg.header.stamp.nanosec = int(self.stamp % 10**9)
            self.pub.publish(msg)

    node = Arm()
    last = None
    started = False
    try:
        deadline = time.monotonic() + 30
        while True:
            rclpy.spin_once(node, timeout_sec=.05)
            try:
                q = node.state()
                ready = q is not None and node.pub.get_subscription_count() > 0
            except RuntimeError:
                if node.reset:
                    raise
                ready = False
            if ready:
                break
            if time.monotonic() > deadline:
                if not sim:
                    raise RuntimeError('Place input/subscriber timeout')
                print('[PLACE] Awaiting input or command subscriber', flush=True)
                deadline = float('inf')
        offsets = q[:5] - np.array(home_angles(config))
        print('[PLACE START] ' + json.dumps(dict(actual_rad=q.tolist(),
              carry_home_error_rad=offsets.tolist())), flush=True)
        if config['environment'] == 'isaac' or config.get('bin_drop'):
            actual_audit = audit(config, q, check_floor=config['environment'] == 'isaac')
        else:
            actual_audit = dict(status='real_carry_model_pose', physical_path_tested=False)
        print('[PLACE ALIGN CHECK] ' + json.dumps(actual_audit), flush=True)
        log.write(json.dumps(dict(event='actual_alignment_audit', actual=q.tolist(),
                                  report=actual_audit)) + '\n')
        log.flush()
        guard = placement_guard(config) if sim else None
        last = q.copy()
        wall_deadline = time.monotonic() + 600
        tracking_since = None
        for name, duration, sample in segments(config, q):
            print(f'[PLACE] {name} | {duration:g} s', flush=True)
            start = node.stamp
            tick = start
            paused = False
            while True:
                rclpy.spin_once(node, timeout_sec=.005)
                current = node.state()
                if sim and (current is None or not node.pub.get_subscription_count()):
                    if not paused:
                        print(f'[PLACE] Feedback interrupted during {name}', flush=True)
                    paused = True
                    continue
                if paused:
                    start += node.stamp - tick
                    tick = node.stamp
                    tracking_since = None
                    paused = False
                    print(f'[PLACE] Resuming {name}', flush=True)
                if not sim and time.monotonic() > wall_deadline:
                    raise RuntimeError('Placement wall timeout')
                if node.stamp - tick < 1e9 / 30:
                    continue
                if sim and np.max(np.abs(current[:5] - last[:5])) > config['tracking_limit_rad']:
                    start += node.stamp - tick
                    tick = node.stamp
                    node.send(last)
                    continue
                tick = node.stamp
                elapsed = (tick - start) / 1e9
                target = sample(min(1., elapsed / duration))
                tracking_since = (tick if tracking_since is None else tracking_since) if np.max(
                    np.abs(current[:5] - last[:5])) > config['tracking_limit_rad'] else None
                if tracking_since is not None and tick - tracking_since >= 1_000_000_000:
                    raise RuntimeError('Placement arm tracking error')
                if guard is not None:
                    guard.check_motion(current, last, target)
                node.send(target)
                last = target
                started = True
                log.write(json.dumps(dict(event='command', stage=name, sim_ns=tick,
                                          actual=current.tolist(), target=target.tolist())) + '\n')
                log.flush()
                if elapsed >= duration:
                    if direct_drop:
                        if name in (BIN_REACH, BIN_LOWER) and np.max(np.abs(current[:5] - target[:5])) > config['tracking_limit_rad']:
                            continue
                        break
                    error = np.max(np.abs(current - target))
                    if name in (BIN_REACH, BIN_LOWER) and config.get('vertical_knots_rad'):
                        # A held object may keep the fingers wider than the commanded grip.
                        error = np.max(np.abs(current[:5] - target[:5]))
                    if error < config['settle_tolerance_rad']:
                        break
                    if not sim and elapsed > duration + config['settle_timeout_seconds']:
                        raise RuntimeError(f'Placement settling timeout: {name}, error={error:.6f}rad')
        print('[CARRY DONE] Arm HOME measured; gripper position preserved.' if config.get('carry_only', False)
              else '[RESET DONE] Arm HOME and gripper open.' if config.get('reset_only', False)
              else '[PLACE DONE] Release and return trajectory completed; object release requires visual review.', flush=True)
    finally:
        if started:
            try:
                q = node.state()
                if q is not None:
                    q[5] = last[5]
                    node.send(q)
            except RuntimeError:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--reset-only', action='store_true')
    parser.add_argument('--carry-only', action='store_true')
    parser.add_argument('--bin-drop', action='store_true')
    parser.add_argument('--bin-front-x', type=float)
    parser.add_argument('--output', type=Path, default=Path.home() / \
                        '.ros/jetrover_manipulation/place.jsonl')
    args = parser.parse_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding='utf-8'))
    config['reset_only'] = args.reset_only
    config['carry_only'] = args.carry_only
    config['bin_drop'] = args.bin_drop
    if args.bin_drop and config['environment'] == 'real' and 'inset_m' in config:
        if args.execute and not all(config.get(k) for k in ('command_topic', 'joint_topic', 'clock_topic', 'ros_joint_names')):
            parser.error('Use the generated hardware mission configuration for execution')
        if args.execute and args.bin_front_x is None:
            parser.error('Hardware bin drop requires the measured bin front X')
        fit_real_bin(config, config['bin_distance'] if args.bin_front_x is None else args.bin_front_x)
    elif args.bin_front_x is not None:
        if not args.bin_drop or config['environment'] != 'isaac':
            parser.error('--bin-front-x requires a supported bin profile')
        fit_bin_reach(config, args.bin_front_x)
    if sum((args.reset_only, args.carry_only, args.bin_drop)) > 1:
        parser.error('Select at most one placement mode')
    if args.bin_drop:
        point = np.asarray(config['release_position_m'], dtype=float)
        if (point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0.
                or not .25 <= config['bin_distance'] <= 2.):
            raise ValueError('Bin drop needs a calibrated release position and approach distance')
    if config['environment'] != 'isaac' and not (args.carry_only or args.bin_drop):
        raise RuntimeError(
            'Hardware placement requires --bin-drop and a calibrated bin configuration')
    if config['environment'] == 'isaac' or args.bin_drop:
        report = audit(config, check_floor=config['environment'] == 'isaac')
    else:
        report = dict(status='real_carry_model_pose', physical_path_tested=False)
    print(('[CARRY CHECK] ' if args.carry_only else '[PLACE CHECK] ') + json.dumps(report), flush=True)
    if not args.execute:
        return
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as log:
        log.write(json.dumps(dict(event='start', config=config, audit=report)) + '\n')
        log.flush()
        try:
            execute(config, log)
        except BaseException as exc:
            log.write(json.dumps(dict(event='error', reason=str(exc))) + '\n')
            raise
        log.write(json.dumps(dict(event='end', physical_release_automatically_verified=False)) + '\n')


if __name__ == '__main__':
    main()
