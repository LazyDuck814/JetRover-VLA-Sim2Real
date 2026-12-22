#!/usr/bin/env python3
"""Hardware-side velocity gate; stays alive when the mission terminal exits."""
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from ros_robot_controller_msgs.msg import MotorsState, MotorState
from drive_watchdog_core import DriveWatchdog


def yaw(q):
    values = (q.x, q.y, q.z, q.w)
    length = math.sqrt(sum(v * v for v in values))
    if not math.isfinite(length) or length < 1e-6:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = (v / length for v in values)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Watchdog(Node):
    def __init__(self):
        super().__init__('jetrover_drive_watchdog')
        self.guard = DriveWatchdog(
            max_linear_speed=self.declare_parameter('max_linear_speed', 0.14).value,
            max_angular_speed=self.declare_parameter('max_angular_speed', 0.55).value)
        self.pub = self.create_publisher(Twist, '/jetrover/hardware/cmd_vel', 1)
        self.motor_pub = self.create_publisher(MotorsState, '/ros_robot_controller/set_motor', 1)
        self.status_pub = self.create_publisher(String, '/jetrover/hardware/drive_status',
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, '/controller/cmd_vel', self.command, 1)
        self.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_raw', self.raw_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.imu, qos_profile_sensor_data)
        self.last_stamp = None
        self.samples = {}
        self.last_record = 0.0
        self.reported_fault = ''
        self.was_moving = False
        path = Path.home() / '.ros/jetrover_bringup/hardware_watchdog.jsonl'
        path.parent.mkdir(parents=True, exist_ok=True)
        self.log = path.open('a', encoding='utf-8', buffering=1)
        self.record('START', pid=os.getpid(), command_timeout_s=self.guard.command_timeout,
                    progress_window_s=self.guard.progress_window, max_linear_speed=self.guard.max_linear_speed,
                    max_angular_speed=self.guard.max_angular_speed)
        self.timer = self.create_timer(
            0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Hardware watchdog active; temporary stream gaps recover after stable zero commands and odometry. Log: ' + str(path))

    def record(self, event, **extra):
        self.log.write(json.dumps(dict(event=event, wall_time=time.time(), monotonic=time.monotonic(),
                                       requested_command=self.guard.requested_command, command=self.guard.command,
                                       output=getattr(self.guard, 'previous_output', (0., 0., 0.)),
                                       pose=self.guard.pose, sensors=self.samples, fault=self.guard.fault, **extra)) + '\n')

    def command(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        unsupported = (msg.linear.z, msg.angular.x, msg.angular.y)
        if any(not math.isfinite(v) or abs(v) > 1e-6 for v in unsupported):
            self.guard.fail('unsupported_velocity_axis')
        self.guard.receive_command(values, time.monotonic())
        if self.guard.moving and values == (0., 0., 0.):
            self.tick()

    def odom(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        if self.last_stamp is not None and stamp <= self.last_stamp:
            if stamp < self.last_stamp:
                self.guard.fail('odometry_timestamp_went_backwards')
            return
        self.last_stamp = stamp
        try:
            p = msg.pose.pose.position
            angle = yaw(msg.pose.pose.orientation)
            self.guard.receive_pose((p.x, p.y, angle), now)
            self.samples['odom'] = dict(received=now, stamp_ns=stamp, yaw=angle,
                                        angular_z=msg.twist.twist.angular.z)
        except ValueError:
            self.guard.fail('invalid_odometry')

    def raw_odom(self, msg):
        try:
            self.samples['odom_raw'] = dict(received=time.monotonic(), yaw=yaw(msg.pose.pose.orientation),
                                            angular_z=msg.twist.twist.angular.z)
        except ValueError:
            self.samples['odom_raw'] = dict(error='invalid_orientation')

    def imu(self, msg):
        self.samples['imu'] = dict(received=time.monotonic(), angular_z=msg.angular_velocity.z)
        if msg.orientation_covariance[0] != -1:
            try:
                self.samples['imu']['yaw'] = yaw(msg.orientation)
            except ValueError:
                self.samples['imu']['orientation_error'] = 'invalid_orientation'

    def stop_motors(self):
        msg = MotorsState()
        for motor_id in (1, 2, 3, 4):
            item = MotorState()
            item.id, item.rps = motor_id, 0.0
            msg.data.append(item)
        self.motor_pub.publish(msg)

    def tick(self):
        now = time.monotonic()
        command = self.guard.output(now)
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = command
        self.pub.publish(msg)
        moving = any(abs(v) > 1e-6 for v in command)
        # During a normal stop, send zero through the same controller as the next
        # forward command. A second motor publisher can deliver an older zero
        # after that forward command because there is no cross-publisher ordering.
        # Keep the direct motor stop for drive faults or a missing controller.
        if not moving and (self.guard.fault or self.pub.get_subscription_count() == 0):
            self.stop_motors()
        if self.guard.fault != self.reported_fault:
            self.reported_fault = self.guard.fault
            self.get_logger().warning(
                '[DRIVE STOP] ' + self.guard.fault if self.guard.fault else '[DRIVE READY] Input streams recovered')
            self.record('FAULT', expected_rotation=self.guard.expected_rotation,
                        measured_rotation=self.guard.rotation, expected_distance=self.guard.expected_distance,
                        measured_distance=self.guard.distance)
        if moving != self.was_moving or now - self.last_record >= 0.2:
            self.record('SAMPLE')
            self.status_pub.publish(String(data=json.dumps(dict(fault=self.guard.fault, output=command,
                                                                command_age_s=None if self.guard.command_time is None else now - self.guard.command_time,
                                                                odom_age_s=None if self.guard.pose_time is None else now - self.guard.pose_time))))
            self.last_record = now
        self.was_moving = moving

    def close(self):
        self.timer.cancel()
        if rclpy.ok():
            for _ in range(6):
                self.pub.publish(Twist())
                self.stop_motors()
                time.sleep(0.05)
            self.pub.wait_for_all_acked(Duration(seconds=0.2))
            self.motor_pub.wait_for_all_acked(Duration(seconds=0.2))
        self.record('SHUTDOWN')
        self.log.close()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Watchdog()

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ignore subsequent interrupts until the bounded stop sequence finishes.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            node.close()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
