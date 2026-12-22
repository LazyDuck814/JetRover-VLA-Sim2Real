#!/usr/bin/env python3
"""Set the wrist for driving and optionally hold the gripper closed."""
import argparse
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter


MOVE_SECONDS = 1.5
WRIST_JOINT = 'joint4'
GRIPPER_JOINT = 'r_joint'


def wait_until(node, condition, timeout, error):
    deadline = time.monotonic() + timeout if timeout is not None else math.inf
    while rclpy.ok() and time.monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=.02)
    raise RuntimeError(error)


def move_real(node, args):
    from servo_controller_msgs.msg import ServoPosition, ServosPosition

    pub = node.create_publisher(ServosPosition, args.command_topic, 5)
    wait_until(node, pub.get_subscription_count, 10., 'Servo controller unavailable')
    positions = [ServoPosition(id=4, position=float(args.wrist_pulse))]
    grip_status = ''
    if args.gripper_pulse is not None:
        positions.append(ServoPosition(id=10, position=args.gripper_pulse))
        grip_status = f', gripper target {args.gripper_pulse:g} pulse'
    pub.publish(ServosPosition(duration=MOVE_SECONDS, position_unit='pulse', position=positions))
    settle = time.monotonic() + MOVE_SECONDS + .2
    wait_until(node, lambda: time.monotonic() >= settle, MOVE_SECONDS + 1.,
               'Interrupted while setting travel wrist')
    return f'servo 4 target {args.wrist_pulse} pulse{grip_status}, command duration elapsed'


def move_isaac(node, args):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from place_plan import ease

    measured = None
    def observe(msg):
        nonlocal measured
        for name, value in zip(msg.name, msg.position):
            if name == WRIST_JOINT and math.isfinite(value):
                measured = float(value)
                break

    pub = node.create_publisher(JointState, args.command_topic, 5)
    node.create_subscription(JointState, args.joint_state_topic, observe, qos_profile_sensor_data)
    clock = node.get_clock()
    wait_until(node, lambda: measured is not None and clock.now().nanoseconds > 0
               and pub.get_subscription_count(), None, 'Isaac wrist, command subscriber or clock unavailable')
    start = clock.now().nanoseconds
    last_clock = start
    initial = measured
    last_sent = start - 50_000_000
    sent_final = False
    message = JointState(name=[WRIST_JOINT])
    grip_position = []
    grip_status = ''
    if args.gripper_rad is not None:
        message.name.append(GRIPPER_JOINT)
        grip_position.append(args.gripper_rad)
        grip_status = f', gripper target {args.gripper_rad:g} rad'

    def step():
        nonlocal last_sent, last_clock, sent_final
        now = clock.now()
        elapsed = (now.nanoseconds - start) / 1e9
        if now.nanoseconds < last_clock:
            raise RuntimeError('Simulation clock reset during travel pose')
        last_clock = now.nanoseconds
        at_target_time = elapsed >= MOVE_SECONDS
        if (at_target_time and not sent_final) or now.nanoseconds - last_sent >= 50_000_000:
            message.header.stamp = now.to_msg()
            wrist_position = initial + (args.wrist_rad - initial) * ease(elapsed / MOVE_SECONDS)
            message.position = [wrist_position, *grip_position]
            pub.publish(message)
            last_sent = now.nanoseconds
            sent_final = at_target_time
        if at_target_time and abs(measured - args.wrist_rad) <= .04:
            return True
        return False

    wait_until(node, step, None, 'Travel pose interrupted')
    return f'{WRIST_JOINT} measured {measured:.3f} rad, target {args.wrist_rad:g} rad{grip_status}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--command-topic', required=True)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument('--wrist-pulse', type=int)
    target.add_argument('--wrist-rad', type=float)
    grip = parser.add_mutually_exclusive_group()
    grip.add_argument('--gripper-pulse', type=float)
    grip.add_argument('--gripper-rad', type=float)
    parser.add_argument('--joint-state-topic')
    parser.add_argument('--clock-topic', default='/clock')
    args, ros_args = parser.parse_known_args()
    simulated = args.wrist_rad is not None
    if simulated:
        if not args.joint_state_topic or not 0 < args.wrist_rad < math.pi / 2:
            parser.error('Isaac requires --joint-state-topic and a wrist angle between 0 and pi/2')
        if args.clock_topic != '/clock':
            ros_args += ['--ros-args', '-r', f'/clock:={args.clock_topic}']
    elif not 0 <= args.wrist_pulse <= 1000:
        parser.error('Servo pulse must be between 0 and 1000')
    if args.gripper_pulse is not None and (simulated or not 0 <= args.gripper_pulse <= 1000):
        parser.error('--gripper-pulse requires hardware mode and a value from 0 to 1000')
    if args.gripper_rad is not None and (not simulated or not 0 <= args.gripper_rad <= 1.5):
        parser.error('--gripper-rad requires Isaac mode and a value from 0 to 1.5')

    rclpy.init(args=ros_args)
    node = Node('jetrover_travel_pose', parameter_overrides=[Parameter('use_sim_time', value=simulated)])
    try:
        result = move_isaac(node, args) if simulated else move_real(node, args)
        print(f'[ARM POSE DONE] Travel pose: {result}', flush=True)
        return 0
    except (RuntimeError, KeyboardInterrupt, ExternalShutdownException) as exc:
        print(f'[ARM POSE FAILED] {exc}', flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
