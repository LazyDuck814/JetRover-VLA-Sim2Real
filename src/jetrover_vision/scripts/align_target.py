#!/usr/bin/env python3
"""Align the base to a detected target and prepare the wrist for grasping."""
import argparse
import json
import math
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from approach_controller import VisualApproachController
from approach_status import GraspConfirmation, PostStopFrames, RealApproach, adapt_status, within_center_band, frame_stamp_ns
from approach_velocity import TurnRest, depth_approach_speed, ramp_velocity, stopping_speed, turn_approach_speed
from approach_wrist import ApproachWrist


class SmoothPublisher:
    """Rate-limit planned motion while keeping an immediate stop for lost input."""

    def __init__(self, node, publisher, args):
        self.node = node
        self.publisher = publisher
        self.args = args
        self.current = (0., 0.)
        self.target = (0., 0.)
        self.turn_limit = math.inf
        self.brake_for_frames = args.velocity_mode == 'direct' and (
            args.distance_reference == 'camera' or getattr(args, 'base_tolerance', None) is not None)
        self.direct_turn_accel = getattr(args, 'direct_turn_accel', .60)
        self.braking_turn = False
        self.braking_forward = False
        self.forward_stopped_ns = None
        self.forward_remaining = None
        self.final_camera = False
        self.previous_camera_error = None
        self.closest_error = None
        self.forward_depth_ns = 0
        self.rotation_sent = False
        self.turn_stopped_ns = None
        self.last_sim = node.get_clock().now().nanoseconds * 1e-9
        self.timer = node.create_timer(.02, self.tick)

    def publish(self, msg):
        if self.braking_turn or self.braking_forward:
            return
        turn = max(-self.turn_limit, min(self.turn_limit, msg.angular.z))
        if self.brake_for_frames:
            previous_turn = self.current[1] or self.target[1]
            if previous_turn and previous_turn * turn <= 0.:
                self.brake_turn()
                return
            if not previous_turn and (turn or not msg.linear.x) and (self.current[0] or self.target[0]):
                self.brake_forward()
                return
        self.target = (msg.linear.x, turn)

    def brake_turn(self):
        self.target = (0., 0.)
        self.braking_turn = True

    def brake_forward(self):
        self.target = (0., 0.)
        self.braking_forward = True

    def coast_on_loss(self):
        if self.braking_forward:
            return True
        if self.target[0] <= 0. or self.current[1] or self.target[1]:
            return False
        if self.forward_remaining is None or self.forward_remaining <= 0.:
            return False
        # Bound travel once, without treating the visibility limit as a grasp point.
        if self.forward_remaining > .150:
            self.forward_remaining = .150
            self.final_camera = False
        return True

    def limit_camera_travel(self, remaining, depth_ns, final=False, aligned=True):
        if depth_ns <= self.forward_depth_ns:
            return
        interval = (depth_ns - self.forward_depth_ns) * 1e-9
        closing = max(0., self.current[0])
        if final and self.previous_camera_error is not None and closing and interval <= .5:
            measured = (self.previous_camera_error - remaining) / interval
            closing = max(closing, min(measured, self.args.forward_speed))
        self.previous_camera_error = remaining if final else None
        self.forward_depth_ns = depth_ns
        self.final_camera = final
        age = max(0., (self.node.get_clock().now().nanoseconds - depth_ns) * 1e-9)
        estimate = max(0., remaining - age * closing)
        if final and (remaining <= GraspConfirmation.FINAL_M or self.closest_error is not None):
            # Only a new, centered observation at rest can restart a spent correction.
            if aligned and self.current == self.target == (0., 0.) and self.forward_remaining == 0.:
                self.closest_error = None
            if self.closest_error is None or remaining < self.closest_error:
                self.closest_error = remaining
            elif self.forward_remaining is not None:
                estimate = min(estimate, self.forward_remaining)
        self.forward_remaining = estimate
        if final and not self.forward_remaining and self.current[0] > 0.:
            self.hard_stop()

    def camera_speed(self, maximum):
        left = self.forward_remaining
        if left is None or left <= 0.:
            return 0.
        # Reserve one control interval plus braking distance.
        a = self.args.linear_accel
        safe = math.sqrt((a * .02) ** 2 + 2 * a * left) - a * .02
        return min(maximum, max(.020, safe), max(.025, 1.5 * left))

    def send(self):
        msg = Twist()
        msg.linear.x = self.current[0]
        msg.angular.z = self.current[1]
        self.publisher.publish(msg)
        if self.brake_for_frames:
            if msg.angular.z:
                self.rotation_sent = True
            elif msg.linear.x:
                self.rotation_sent = False
            elif self.rotation_sent and self.current == (0., 0.):
                self.turn_stopped_ns = self.node.get_clock().now().nanoseconds
                self.rotation_sent = False

    def hard_stop(self):
        self.current = self.target = (0., 0.)
        self.braking_turn = False
        self.braking_forward = False
        self.forward_stopped_ns = None
        self.send()

    def tick(self):
        now_ns = self.node.get_clock().now().nanoseconds
        now = now_ns * 1e-9
        dt = now - self.last_sim
        self.last_sim = now
        if dt < 0:
            self.hard_stop()
            return
        if self.brake_for_frames:
            if self.forward_remaining is not None and (self.target[0] > 0. or self.current[0] > 0.):
                speed = self.current[0]
                self.forward_remaining -= speed * dt
                braking = speed * speed / (2 * self.args.linear_accel)
                if self.final_camera:
                    # Recompute between Depth frames, including the next command interval.
                    left = self.forward_remaining
                    if left <= 0. or (speed > 0. and left <= braking + speed * .02):
                        self.forward_remaining = 0.
                        self.hard_stop()
                        self.forward_stopped_ns = now_ns
                        return
                    cap = self.camera_speed(self.target[0])
                    self.target = (min(self.target[0], cap), self.target[1])
                elif self.forward_remaining <= braking + speed * dt * .5:
                    self.brake_forward()
            self.current = ramp_velocity(self.current, self.target, dt,
                                         self.args.linear_accel, self.direct_turn_accel)
            if self.current == (0., 0.):
                self.braking_turn = False
                if self.braking_forward:
                    self.braking_forward = False
                    self.forward_stopped_ns = now_ns
        elif self.args.velocity_mode == 'direct':
            self.current = self.target
        else:
            self.current = ramp_velocity(self.current, self.target, dt,
                                         self.args.linear_accel, self.args.angular_accel)
        self.send()


class ApproachTrace:
    """Read-only observations of the camera, velocity gate and chassis."""

    def __init__(self, node):
        self.node = node
        self.previous = None
        self.forward_mm = 0.
        self.command_mm = self.command_speed = 0.
        self.odom_stamp = self.cmd_stamp = None
        self.odom_speed = self.cmd = '-'
        self.last_wall = time.monotonic()
        self.last_source = None
        node.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel', self.command, qos_profile_sensor_data)

    @staticmethod
    def pair(v, w):
        return f'({v:.4f},{w:.3f})'

    def command(self, msg):
        now = self.node.get_clock().now().nanoseconds
        self.command_mm = self.command_travel(now)
        self.command_speed = msg.linear.x
        self.cmd = self.pair(msg.linear.x, msg.angular.z)
        self.cmd_stamp = now

    def command_travel(self, now):
        dt = 0 if self.cmd_stamp is None else max(0, now - self.cmd_stamp)
        return self.command_mm + self.command_speed * dt * 1e-6

    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.previous and stamp > self.odom_stamp:
            x, y, c, s = self.previous
            self.forward_mm += 1000 * ((p.x - x) * c + (p.y - y) * s)
        self.previous = (p.x, p.y, 1 - 2*(q.y*q.y + q.z*q.z), 2*(q.w*q.z + q.x*q.y))
        self.odom_stamp = stamp
        self.odom_speed = self.pair(msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def report(self, frame, phase):
        node = self.node
        z = frame.get('distance_m')
        source = frame.get('source', 'yolo') if frame.get('found') else 'lost'
        wall = time.monotonic()
        if (z is None or z > .40) and source == self.last_source and wall - self.last_wall < 2. and phase != 'reached':
            return
        self.last_source, self.last_wall = source, wall
        now = node.get_clock().now().nanoseconds
        def age(t):
            return '-' if t is None else str(round((now-t)/1e6))
        depth = '-' if z is None else f'{z*1000:.1f}'
        error = '-' if z is None else f'{(z-node.args.distance)*1000:+.1f}'
        travel = '-' if self.odom_stamp is None else f'{self.forward_mm:.1f}'
        wrist = node.wrist.feedback
        joint = '-' if wrist is None else f'{wrist[1]:.4f}'
        print(f'[ALIGN TRACE] sim={now/1e9:.3f} {phase} src={source} x={frame.get("grasp_x")} '
              f'depth_mm={depth} err_mm={error} depth_age_ms={age(frame.get("depth_stamp_ns"))} '
              f'j4={joint} wrist_ready={frame.get("wrist_ready")} target={self.pair(*node.velocity.target)} '
              f'sent={self.pair(*node.velocity.current)} cmd_vel={self.cmd} cmd_age_ms={age(self.cmd_stamp)} '
              f'cmd_fwd_mm={self.command_travel(now):.1f} odom={self.odom_speed} '
              f'odom_fwd_mm={travel} odom_age_ms={age(self.odom_stamp)}', flush=True)


class Adapter(Node):
    def __init__(self, controller, args, velocity):
        super().__init__('jetrover_target_adapter')
        self.controller = controller
        self.args = args
        self.velocity = velocity
        self.last = None
        self.next_log_wall = 0.
        self.reached = False
        self.straight = False
        self.range_memory = RealApproach() if velocity.brake_for_frames else None
        sim = args.use_sim_time == 'true'
        self.confirmation = GraspConfirmation() if sim and args.wrist_goal is not None else None
        self.trace = ApproachTrace(self) if self.confirmation else None
        self.occluded_grasp = False
        # Joint and IMU packets can arrive a physics tick before /clock.
        slop_ns = 50_000_000 if sim else 0
        self.post_stop_frames = self.turn_rest = None
        if self.range_memory:
            self.post_stop_frames = PostStopFrames(0. if sim else .15)
            self.turn_rest = (TurnRest(hold_ns=0, quiet_ns=0, clock_slop_ns=slop_ns)
                              if sim else TurnRest())
        self.last_status_wall = 0.
        self.last_seen_wall = None
        self.last_depth_wall = None
        self.bin_last_pose = None
        self.bin_close_stamp = 0
        self.bin_odom_active = False
        if sim and args.base_tolerance is not None:
            self.bin_tf = Buffer(node=self)
            self.bin_listener = TransformListener(self.bin_tf, self)
            self.create_timer(.02, self.bin_odom_tick)
        self.bin_reason = 'no observation received'
        self.bin_next_log = 0.
        self.wrist = None
        if args.wrist_goal is not None:
            self.wrist = ApproachWrist(args.wrist_goal, args.wrist_base_stop_x, args.wrist_image_margin,
                                       slop_ns, settle_ns=0 if sim else ApproachWrist.SETTLE_NS,
                                       start_x=args.wrist_start_x)
            self.wrist_pub = self.create_publisher(JointState, args.arm_command_topic, 5)
            self.create_subscription(JointState, args.joint_state_topic, self.joint_callback, qos_profile_sensor_data)
        if not sim:
            self.create_timer(5., self.diagnostics)
        self.create_subscription(String, args.status_topic, self.callback, 1)
        if self.range_memory:
            # The previous Nav2 command can still be turning the base at handover.
            self.velocity.hard_stop()
            self.turn_rest.start(self.get_clock().now().nanoseconds)
            self.create_subscription(Imu, '/imu', self.imu_callback, qos_profile_sensor_data)

    def joint_callback(self, msg):
        if 'joint4' not in msg.name or len(msg.name) != len(msg.position):
            return
        stamp = msg.header.stamp
        self.wrist.observe_joint(msg.position[msg.name.index('joint4')], stamp.sec * 10**9 + stamp.nanosec)

    def update_wrist(self, result, aligned):
        now = self.get_clock().now()
        target = self.wrist.next_command(result, now.nanoseconds, aligned)
        if target is not None:
            msg = JointState()
            msg.header.stamp = now.to_msg()
            msg.name = ['joint4']
            msg.position = [target]
            self.wrist_pub.publish(msg)
        return self.wrist.constrain_range(result, now.nanoseconds)

    def start_turn_rest(self):
        if self.velocity.turn_stopped_ns is not None:
            self.turn_rest.start(self.velocity.turn_stopped_ns)
            self.velocity.turn_stopped_ns = None

    def imu_callback(self, msg):
        self.start_turn_rest()
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        rate = msg.angular_velocity.z
        self.turn_rest.observe(ns, rate)

    def stop_for_frame(self):
        self.velocity.hard_stop()
        self.post_stop_frames.stop(self.get_clock().now().nanoseconds)
        self.range_memory.clear()
        self.reached = False

    def depth_timed_out(self, now, started):
        seen = self.last_depth_wall if self.last_depth_wall is not None else started
        return self.wrist is None and bool(self.range_memory) and now - seen >= self.args.depth_timeout

    def direct_frame(self, result):
        if self.velocity.forward_stopped_ns is not None:
            self.post_stop_frames.stop(self.velocity.forward_stopped_ns)
            self.velocity.forward_stopped_ns = None
        if not result['found']:
            if (self.confirmation and self.straight and not result.get('stale', True)
                    and not result.get('conflicting_id') and self.velocity.coast_on_loss()):
                self.controller.last_status_time = self.controller.now()
                result['range_block'] = 'continue_forward'
                return None, False
            self.straight = False
            if (self.velocity.braking_turn or self.velocity.target != (0., 0.)
                    or self.velocity.current != (0., 0.)):
                self.stop_for_frame()
            if self.confirmation and self.confirmation.close_view:
                now_ns = self.get_clock().now().nanoseconds
                lost = self.confirmation.lost_close_view(result, now_ns)
                self.start_turn_rest()
                if (lost and self.wrist.fresh_feedback(now_ns)
                        and abs(self.wrist.feedback[1] - self.wrist.goal) <= self.wrist.TOLERANCE_RAD
                        and (self.turn_rest.started_ns is None or self.turn_rest.settled_at(now_ns) is not None)):
                    self.occluded_grasp = self.reached = True
                    return None, False
                if self.confirmation.close_view:
                    return result, False
            if self.wrist:
                self.update_wrist(result, aligned=False)
            return result, False

        if self.velocity.braking_turn or self.velocity.braking_forward:
            return None, False
        self.start_turn_rest()
        if self.turn_rest.started_ns is not None:
            settled_ns = self.turn_rest.settled_at(self.get_clock().now().nanoseconds)
            if settled_ns is None:
                return None, False
            self.post_stop_frames.stop(settled_ns)
        if not self.post_stop_frames.accepts(result):
            return None, False
        self.turn_rest.reset()

        turn = self.velocity.target[1] or self.velocity.current[1]
        if self.wrist:
            result = self.update_wrist(result, result['direction'] == 'center' and not turn)
            if self.confirmation:
                centered = within_center_band(result, self.args.center_margin)
                self.confirmation.update_distance(
                    result, self.args.distance, centered,
                    self.velocity.current == self.velocity.target == (0., 0.))
                self.confirmation.remember(result, self.args.distance, self.args.center_margin)
                if self.confirmation.too_close_stamp is not None:
                    self.stop_for_frame()
                    return None, False
                if self.confirmation.final_alignment:
                    result.pop('steering_margin', None)
                    result['direction'] = ('center' if centered else
                                           'left' if result['grasp_x'] < result['width'] // 2 else 'right')
        base_range = self.args.distance_reference == 'base'
        near = (result['depth_valid'] and (result['base_forward_m'] <= self.args.target_x if base_range
                                           else result['distance_m'] <= self.args.distance)
                and (self.wrist is None or result.get('wrist_ready')))
        steering_margin = result.get('steering_margin', self.args.center_margin)
        metric = 'base_lateral_m' in result
        final_camera = (self.confirmation.final_alignment if self.confirmation else
                        not base_range and result['depth_valid'] and result['distance_m'] <= self.args.distance + .03)
        centered = (result['direction'] == 'center' if metric or final_camera else
                    within_center_band(result, steering_margin * 1.25))
        keep_straight = (self.straight and not near and (self.wrist is None or result['depth_valid'])
                         and centered)
        moving_forward = self.velocity.target[0] or self.velocity.current[0]
        if moving_forward and not turn and not keep_straight and (near or self.straight):
            if near and self.confirmation:
                self.velocity.hard_stop()
            elif result['depth_valid']:
                self.velocity.brake_forward()
                self.range_memory.clear()
                self.reached = False
            else:
                self.stop_for_frame()
            self.straight = False
            return None, False
        self.straight = keep_straight
        # Finish an active bin correction inside the band to avoid repeated stops at 12 mm.
        if metric and turn and self.args.use_sim_time == 'true':
            y = result['base_lateral_m']
            if y * turn > 0 and abs(y) > self.args.base_tolerance / 2:
                result.update(direction='left' if y > 0 else 'right', reached=False)
        if turn and result['direction'] != ('left' if turn > 0 else 'right'):
            self.velocity.brake_turn()
            self.range_memory.clear()
            self.reached = False
            return None, False
        width = result['width']
        if metric:
            error = abs(result['base_lateral_m']) / result['base_forward_m']
            margin = self.args.base_tolerance / result['base_forward_m']
            if turn and self.args.use_sim_time == 'true':
                margin *= .5
        else:
            error = abs(result['grasp_x'] - width // 2) / width
            margin = int(width * steering_margin) / width
        self.velocity.turn_limit = turn_approach_speed(
            error, margin,
            self.args.turn_speed, self.args.align_turn_speed, getattr(self.args, 'min_turn_speed', 0.))
        return result, keep_straight

    def projected_bin(self):
        base = self.args.base_frame
        try:
            tf = self.bin_tf.lookup_transform_full(
                base, Time(), base, Time(nanoseconds=self.bin_close_stamp), 'odom')
        except TransformException:
            return None
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        if stamp < self.bin_close_stamp or not -50_000_000 <= self.get_clock().now().nanoseconds - stamp <= 150_000_000:
            return None
        x, y = self.bin_last_pose
        t, q = tf.transform.translation, tf.transform.rotation
        c = 1 - 2 * (q.y*q.y + q.z*q.z)
        s = 2 * (q.w*q.z + q.x*q.y)
        return t.x + c*x - s*y, t.y + s*x + c*y

    def bin_in_reach(self, front_x):
        return 0. < front_x <= self.args.target_x + .010

    def bin_odom_tick(self):
        if not self.bin_odom_active or self.reached:
            return
        pose = self.projected_bin()
        if pose is None:
            self.velocity.hard_stop()
            self.bin_reason = 'missing odometry'
            return
        if not (0 < pose[0] <= .55 and abs(pose[1]) <= self.args.base_tolerance):
            self.velocity.hard_stop()
            self.bin_reason = 'odometry outside aligned approach'
            return False
        x, y = pose
        remaining = x - self.args.target_x
        if self.bin_in_reach(x):
            self.velocity.hard_stop()
            self.bin_odom_active = False
            start_x = self.bin_last_pose[0]
            self.bin_last_pose = pose
            self.reached = True
            print(f'[BIN] Odometry approach complete anchor_x={start_x:.4f} '
                  f'odom_delta_x={start_x-x:.4f} front_x={x:.4f}', flush=True)
        else:
            self.bin_reason = f'odom x={x:.3f} y={y:.3f}'
            cmd = Twist()
            cmd.linear.x = depth_approach_speed(remaining, self.args.forward_speed,
                                                self.args.slowdown_distance, self.args.crawl_speed)
            self.controller.last_status_time = self.controller.now()
            self.velocity.publish(cmd)
        return True

    def callback(self, msg):
        trace = getattr(self, 'trace', None)
        frame = {}
        phase = 'invalid_input'
        try:
            target_x = self.args.target_x if self.args.distance_reference == 'base' else None
            result = adapt_status(json.loads(msg.data), self.args.distance,
                                  self.args.center_margin, target_x, self.args.base_frame,
                                  self.args.camera_depth_offset, getattr(self.args, 'drive_center_margin', None),
                                  getattr(self.args, 'base_tolerance', None))
            now = time.monotonic()
            self.last_status_wall = now
            if target_x is not None:
                self.bin_reason = result.get('reason') or 'missing depth or TF'
                use_bin_odom = self.args.use_sim_time == 'true' and self.args.base_tolerance is not None
                if use_bin_odom:
                    visible = result['depth_valid'] and result['found']
                    if result.get('align_only') and result['direction'] == 'center':
                        self.bin_odom_active = False
                        self.velocity.hard_stop()
                        self.bin_reason = 'outside approach window'
                        return
                    turning = self.velocity.current[1] or self.velocity.target[1]
                    if result.get('conflicting_id') or turning:
                        self.bin_close_stamp = 0
                    elif self.bin_close_stamp:
                        # Once odometry takes over, a new box may end travel but cannot extend it.
                        arrived = visible and result['direction'] == 'center' and self.bin_in_reach(result['base_forward_m'])
                        if not arrived and (self.bin_odom_active or not visible
                                            or result.get('source') == 'depth_track'
                                            or result['direction'] != 'center'):
                            self.bin_odom_active = True
                            if self.bin_odom_tick() is not False or not visible:
                                return
                    self.bin_odom_active = False
                if result.get('depth_valid') and 'base_lateral_m' in result:
                    self.bin_last_pose = (result['base_forward_m'], result['base_lateral_m'])
                    self.bin_reason = f'{result.get("source", "yolo")} base_z={result["target_xyz_base"][2]:.3f} {self.bin_reason}'
                if use_bin_odom and visible:
                    centered = result['direction'] == 'center' and not turning and not result.get('conflicting_id')
                    if centered and self.bin_in_reach(result['base_forward_m']):
                        self.velocity.hard_stop()
                        self.reached = True
                        return
                    stamp = result.get('depth_stamp_ns') or frame_stamp_ns(result)
                    self.bin_close_stamp = stamp if centered and 0 < result['base_forward_m'] <= .55 else 0
            if result.get('found') and (self.range_memory or result.get('depth_valid')):
                self.last_seen_wall = self.last_status_wall
                if self.confirmation:
                    self.confirmation.close_view = None
            if result['depth_valid']:
                self.last_depth_wall = now
            if self.confirmation:
                self.confirmation.retain_steering(result)
                if result.get('align_only'):
                    result.update(depth_valid=False, reached=False, range_block='outside approach window')
            keep_straight = False
            if self.post_stop_frames:
                frame = result
                phase = 'braking' if self.velocity.braking_turn or self.velocity.braking_forward else 'post_stop_frame'
                result, keep_straight = self.direct_frame(result)
                if result is None:
                    phase = frame.get('range_block') or phase
                    if self.turn_rest.started_ns is not None:
                        phase = 'imu_settle'
                    return
                frame = result
                phase = result.get('range_block') or result.get('reason') or 'tracking'
            use_depth_memory = (self.range_memory and target_x is None and self.wrist is None
                                and not getattr(self.args, 'require_live_depth', False))
            self.reached = (self.range_memory.observe(result, self.last_status_wall, self.args.distance)
                            if use_depth_memory else bool(result['reached']))
            if self.range_memory and self.reached and (
                    self.velocity.target != (0., 0.) or self.velocity.current != (0., 0.)):
                self.stop_for_frame()
                phase = 'stop_for_frame'
                return
            speed = 0.
            if result['depth_valid'] and (target_x is None or self.args.velocity_mode != 'direct'
                                          or self.args.base_tolerance is not None):
                if target_x is not None:
                    remaining = result['base_forward_m'] - target_x
                elif self.wrist is not None and not result.get('wrist_ready'):
                    remaining = result['base_forward_m'] - self.wrist.base_stop_x
                    if self.confirmation:
                        self.velocity.limit_camera_travel(remaining, result.get('depth_stamp_ns') or frame_stamp_ns(result))
                    else:
                        self.velocity.forward_remaining = None
                else:
                    remaining = result['distance_m'] - self.args.distance
                    depth_stamp = result.get('depth_stamp_ns')
                    if self.confirmation:
                        depth_stamp = depth_stamp or frame_stamp_ns(result)
                    if self.args.velocity_mode == 'direct' and depth_stamp:
                        self.velocity.limit_camera_travel(remaining, depth_stamp,
                                                          bool(self.confirmation and result.get('wrist_ready')),
                                                          within_center_band(result, self.args.center_margin))
                if target_x is not None and self.args.velocity_mode != 'direct':
                    speed = stopping_speed(remaining, self.args.forward_speed, self.args.linear_accel)
                else:
                    speed = depth_approach_speed(remaining, self.args.forward_speed,
                                                 self.args.slowdown_distance, getattr(self.args, 'crawl_speed', None))
                    if self.confirmation and result.get('wrist_ready') and remaining > 0.:
                        speed = self.velocity.camera_speed(speed)
                    elif target_x is None and self.args.velocity_mode == 'direct' and result.get('wrist_ready'):
                        speed = min(speed, max(.02, remaining * 3.))
                self.controller.set_parameters([Parameter('approach_linear_speed', value=speed)])
            if result['found'] or not self.range_memory:
                control_result = result
                if keep_straight and result['direction'] != 'center':
                    control_result = dict(result, direction='center', reached=False)
                self.controller.status_callback(String(data=json.dumps(control_result)))
                if self.range_memory and self.velocity.target[0] > 0. and self.velocity.target[1] == 0.:
                    self.straight = True
            forward, angular = self.velocity.target
            if trace:
                return
            summary = (result['found'], result['direction'], bool(forward), bool(angular), result['reached'])
            if self.reached or self.last is None or (summary != self.last and now >= self.next_log_wall):
                age_ms = (round((self.get_clock().now().nanoseconds - self.wrist.feedback[0]) / 1e6, 1)
                          if self.wrist and self.wrist.feedback else None)
                distance = (f'base_y={result.get("base_lateral_m")} target_x={target_x}'
                            if target_x is not None else
                            f'camera_distance={result.get("distance_m")} stop_distance={self.args.distance}')
                print(f'[TARGET ALIGN] source={result.get("source", "yolo") if result["found"] else "lost"} '
                      f'direction={result["direction"]} x={result.get("grasp_x")} '
                      f'{distance} '
                      f'reached={result["reached"]} '
                      f'wrist_ready={result.get("wrist_ready")} base_x={result.get("base_forward_m")} '
                      f'cmd=({forward:.3f},{angular:.3f}) '
                      f'wrist_age_ms={age_ms} reason={result.get("range_block") or result.get("reason")}', flush=True)
                self.last = summary
                self.next_log_wall = now + 2.
        except (ValueError, TypeError, KeyError, AttributeError) as exc:
            phase = f'input_error={exc}'
            if self.range_memory:
                self.straight = False
                self.stop_for_frame()
            self.reached = False
            self.controller.stop()
        finally:
            if trace:
                trace.report(frame, 'reached' if self.reached else phase)

    def diagnostics(self):
        now = time.monotonic()
        if self.turn_rest and self.turn_rest.started_ns is not None:
            if self.turn_rest.settled_at(self.get_clock().now().nanoseconds) is None:
                print('[TURN WAIT] Holding zero velocity until fresh /imu confirms rotation has settled.', flush=True)
        age = None if not self.last_status_wall else round(now - self.last_status_wall, 2)
        lost = None if self.last_seen_wall is None else round(now - self.last_seen_wall, 2)
        if age is None or age > 2 or (self.last and not self.last[0]):
            print(f'[TARGET WAIT] status_wall_age_s={age} last_seen_wall_age_s={lost}; waiting for fresh detection, no blind search rotation', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--turn-speed', type=float, default=1.)
    p.add_argument('--align-turn-speed', type=float, default=None)
    p.add_argument('--min-turn-speed', type=float, default=0.,
                   help='Minimum visual turn speed outside the centered band (rad/s)')
    p.add_argument('--velocity-mode', choices=['smooth', 'direct'], default='smooth')
    p.add_argument('--forward-speed', type=float, default=.08)
    p.add_argument('--crawl-speed', type=float, help='Final approach speed in m/s (default: 25%% of forward speed)')
    p.add_argument('--distance', type=float, default=.35)
    p.add_argument('--camera-depth-offset', type=float, default=0.)
    p.add_argument('--slowdown-distance', type=float, default=.06,
                   help='Remaining metres where camera approach begins to slow down')
    p.add_argument('--distance-reference', choices=['base', 'camera'], default='base',
                   help='Use base-frame X or camera depth for approach')
    p.add_argument('--base-frame', default='base_link')
    p.add_argument('--base-tolerance', type=float, help='Maximum lateral error for bin release (m)')
    p.add_argument('--target-x', type=float, default=.25,
                   help='Approach stop X in base_link metres; replaces camera distance as the reached condition')
    p.add_argument('--center-margin', type=float, default=.02)
    p.add_argument('--drive-center-margin', type=float,
                   help='Wider center band until the final 3 cm of camera approach')
    p.add_argument('--linear-accel', type=float, default=.2)
    p.add_argument('--angular-accel', type=float, default=3.)
    p.add_argument('--direct-turn-accel', type=float, default=.60,
                   help='Acceleration for direct camera alignment turns (rad/s²)')
    p.add_argument('--depth-timeout', type=float, default=5.,
                   help='Seconds without measured depth before resuming exploration')
    p.add_argument('--require-live-depth', choices=['true', 'false'], default='false')
    p.add_argument('--lost-target-timeout', type=float, default=15.,
                   help='Wall seconds without a valid target before returning to exploration')
    p.add_argument('--status-topic', default='/vision/target_status')
    p.add_argument('--cmd-vel-topic', default='/cmd_vel')
    p.add_argument('--wrist-goal', type=float)
    p.add_argument('--wrist-base-stop-x', type=float, default=.30)
    p.add_argument('--wrist-start-x', type=float)
    p.add_argument('--wrist-image-margin', type=float, default=.08)
    p.add_argument('--joint-state-topic', default='/joint_states')
    p.add_argument('--arm-command-topic', default='/arm_joint_commands')
    p.add_argument('--use-sim-time', choices=['true', 'false'], default='true')
    args, ros_args = p.parse_known_args()
    args.require_live_depth = args.require_live_depth == 'true'
    if args.align_turn_speed is None:
        args.align_turn_speed = args.turn_speed
    if not math.isfinite(args.align_turn_speed) or not 0 < args.align_turn_speed <= 1.5:
        p.error('Invalid alignment turn speed')
    if not 0 <= args.min_turn_speed <= min(args.align_turn_speed, args.turn_speed):
        p.error('Minimum turn speed cannot exceed alignment or maximum turn speed')
    max_forward = .30 if args.use_sim_time == 'true' and args.velocity_mode == 'direct' else .15
    sim_bin = args.use_sim_time == 'true' and args.velocity_mode == 'direct' and args.base_tolerance is not None
    if sim_bin:
        max_forward = .42
    max_turn = 1.80 if sim_bin or (args.use_sim_time == 'true' and args.wrist_goal is not None) else 1.5
    if args.crawl_speed is not None and not 0 < args.crawl_speed <= args.forward_speed:
        p.error('Crawl speed must be positive and at most the forward speed')
    if not 0 < args.turn_speed <= max_turn or not 0 < args.forward_speed <= max_forward or not 0 < args.distance < 2.5 or not 0 <= args.center_margin < .5:
        p.error('Invalid speed, distance or center margin')
    if args.drive_center_margin is not None and not args.center_margin <= args.drive_center_margin < .5:
        p.error('Drive center margin must be at least the final center margin and below 0.5')
    if not all(math.isfinite(v) and v > 0 for v in (args.linear_accel, args.angular_accel,
                                                  args.direct_turn_accel, args.lost_target_timeout,
                                                  args.depth_timeout)):
        p.error('Acceleration limits must be positive and finite')
    if not math.isfinite(args.target_x) or not .1 <= args.target_x <= 1.:
        p.error('target-x must be in [0.1,1.0] metres')
    if args.base_tolerance is not None and (args.distance_reference != 'base' or not 0 < args.base_tolerance < args.target_x):
        p.error('base-tolerance requires base distance and a positive tolerance below target-x')
    if not math.isfinite(args.camera_depth_offset) or not 0 <= args.camera_depth_offset <= .1:
        p.error('Invalid camera depth offset')
    if not math.isfinite(args.slowdown_distance) or args.slowdown_distance <= 0.:
        p.error('Approach slowdown distance must be positive and finite')
    if args.wrist_goal is not None and (args.velocity_mode != 'direct' or args.distance_reference != 'camera'
                                        or not 0 < args.wrist_goal < math.pi / 2
                                        or not .1 <= args.wrist_base_stop_x <= 1.
                                        or (args.wrist_start_x is not None and not args.wrist_start_x > args.wrist_base_stop_x)
                                        or not 0 <= args.wrist_image_margin < .5):
        p.error('Wrist transition requires direct camera approach and valid wrist limits')
    rclpy.init(args=ros_args + ['--ros-args', '-r', f'/controller/cmd_vel:={args.cmd_vel_topic}',
                                '-p', f'use_sim_time:={args.use_sim_time}',
                                '-r', '/vision/target_metric_status:=/jetrover_vision/approach_input',
                                '-r', '/vision/mission/state:=/jetrover_vision/mission_state'])
    controller = VisualApproachController()
    controller.set_parameters([
        Parameter('use_sim_time', value=args.use_sim_time == 'true'),
        Parameter('enable_search_spin', value=False),
        Parameter('detection_hold_sec', value=0.0),
        Parameter('lost_timeout', value=.35 if args.velocity_mode == 'direct' else 1.0),
        Parameter('depth_hold_sec', value=1.5 if args.velocity_mode == 'direct' and args.wrist_goal is None
                  and not args.require_live_depth else 0.0),
        Parameter('align_without_depth', value=args.velocity_mode == 'direct'),
        Parameter('approach_linear_speed', value=args.forward_speed),
        Parameter('turn_angular_speed', value=args.turn_speed),
        Parameter('align_turn_speed', value=args.align_turn_speed),
    ])
    smooth = SmoothPublisher(controller, controller.cmd_pub, args)
    controller.cmd_pub = smooth
    controller.state_callback(String(data='APPROACH_TARGET'))
    adapter = Adapter(controller, args, smooth)
    approach_started = time.monotonic()
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(adapter)
    print(f'[APPROACH] reference={args.distance_reference} | turn={args.min_turn_speed:.2f}–{args.turn_speed:.2f} rad/s '
          f'| forward={args.forward_speed:.2f} m/s', flush=True)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=.1)
            if adapter.confirmation and adapter.confirmation.overshoot is not None:
                print(f'[APPROACH LOST] Too close after stop: depth={adapter.confirmation.overshoot:.4f}m '
                      f'target={args.distance:.4f}m', flush=True)
                break
            if adapter.trace and time.monotonic() - (adapter.last_status_wall or approach_started) >= 2.:
                adapter.trace.report({}, 'no_target_message')
            if adapter.reached and smooth.target == (0., 0.) and smooth.current == (0., 0.):
                if args.distance_reference == 'base' and args.base_tolerance is not None:
                    print(f'[BIN FRONT X] {adapter.bin_last_pose[0]:.6f}', flush=True)
                if adapter.occluded_grasp:
                    view = adapter.confirmation.close_view
                    print(f'[APPROACH DONE] CLOSE_TARGET_LOST -> VLA | last_x={view["grasp_x"]} '
                          f'depth={view["distance_m"]:.3f}m | misses={adapter.confirmation.misses}', flush=True)
                else:
                    print('[APPROACH DONE] Center, distance and zero velocity confirmed.', flush=True)
                break
            now = time.monotonic()
            if args.distance_reference == 'base' and now >= adapter.bin_next_log:
                adapter.bin_next_log = now + 2.
                age = now - (adapter.last_depth_wall or approach_started)
                print(f'[BIN ALIGN] last_xy={adapter.bin_last_pose} depth_age={age:.1f}s '
                      f'cmd={smooth.current} reason={adapter.bin_reason}', flush=True)
            if sim_bin or (args.use_sim_time == 'true' and args.wrist_goal is not None):
                continue
            if adapter.depth_timed_out(now, approach_started):
                print(f'[APPROACH LOST] Bin range lost at {adapter.bin_last_pose} | {adapter.bin_reason}'
                      if args.distance_reference == 'base' else '[APPROACH LOST] Depth timeout.', flush=True)
                break
            seen = adapter.last_seen_wall if adapter.last_seen_wall is not None else approach_started
            if now - seen >= args.lost_target_timeout:
                print('[APPROACH LOST] Target absent for timeout.', flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            smooth.hard_stop()
        executor.shutdown()
        adapter.destroy_node()
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
