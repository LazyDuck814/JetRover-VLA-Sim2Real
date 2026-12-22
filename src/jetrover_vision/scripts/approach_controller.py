#!/usr/bin/env python3
import json
import os

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class VisualApproachController(Node):
    ACTIVE_STATES = {'APPROACH_TARGET'}

    def __init__(self):
        super().__init__('visual_approach_controller')
        self.declare_parameter('cmd_vel_topic', '/controller/cmd_vel')
        self.declare_parameter('target_status_topic', '/vision/target_metric_status')
        self.declare_parameter('mission_state_topic', '/vision/mission/state')
        self.declare_parameter('search_angular_speed', 0.25)
        self.declare_parameter('search_linear_speed', 0.08)
        self.declare_parameter('search_turn_interval', 2.0)
        self.declare_parameter('search_forward_interval', 1.5)
        self.declare_parameter('approach_linear_speed', 0.08)
        self.declare_parameter('turn_angular_speed', 0.22)
        self.declare_parameter('lost_timeout', 1.0)
        self.declare_parameter('enable_search_spin', True)
        self.declare_parameter('require_valid_depth', True)
        self.declare_parameter('depth_hold_sec', 1.5)
        self.declare_parameter('detection_hold_sec', 1.5)
        self.declare_parameter('align_without_depth', True)
        self.declare_parameter('align_turn_speed', 0.12)
        self.declare_parameter('machine_type', os.environ.get('MACHINE_TYPE', 'JetRover_Mecanum'))

        self.mission_state = 'IDLE'
        self.last_status_time = 0.0
        self.search_start_time = self.now()
        self.machine_type = self.get_parameter('machine_type').value
        self.last_found_time = 0.0
        self.last_depth_valid_time = 0.0
        self.last_direction = ''

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, 1)
        self.create_subscription(String, self.get_parameter(
            'target_status_topic').value, self.status_callback, 1)
        self.create_subscription(String, self.get_parameter(
            'mission_state_topic').value, self.state_callback, 1)
        self.create_timer(0.2, self.watchdog)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def state_callback(self, msg):
        previous = self.mission_state
        self.mission_state = msg.data
        if previous in self.ACTIVE_STATES and self.mission_state not in self.ACTIVE_STATES:
            self.stop()
        if previous not in self.ACTIVE_STATES and self.mission_state in self.ACTIVE_STATES:
            self.search_start_time = self.last_status_time = self.now()

    def status_callback(self, msg):
        if self.mission_state not in self.ACTIVE_STATES:
            return
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        now = self.now()
        self.last_status_time = now
        found = bool(status.get('found', False))
        depth_valid = bool(status.get('depth_valid', False))
        direction = status.get('direction', '') or self.last_direction

        if found:
            self.last_found_time = now
            if status.get('direction'):
                self.last_direction = status.get('direction')
        if depth_valid:
            self.last_depth_valid_time = now

        if not found:
            if self.last_found_time > 0.0 and (now - self.last_found_time) <= float(self.get_parameter('detection_hold_sec').value):
                self.hold_or_align(direction)
                return
            self.search()
            return

        self.search_start_time = now
        if self.as_bool(self.get_parameter('require_valid_depth').value) and not depth_valid:
            if self.last_depth_valid_time > 0.0 and (now - self.last_depth_valid_time) <= float(self.get_parameter('depth_hold_sec').value):
                self.hold_or_align(direction)
                return
            if self.as_bool(self.get_parameter('align_without_depth').value):
                self.hold_or_align(direction)
                return
            self.search()
            return
        if bool(status.get('reached', False)):
            self.stop()
            return

        twist = Twist()
        linear_speed = float(self.get_parameter('approach_linear_speed').value)
        turn_speed = float(self.get_parameter('turn_angular_speed').value)

        if direction == 'left':
            self.apply_turn(twist, turn_speed, linear_speed)
        elif direction == 'right':
            self.apply_turn(twist, -turn_speed, linear_speed)
        elif direction == 'center':
            twist.linear.x = linear_speed
        else:
            self.search()
            return

        self.cmd_pub.publish(twist)

    def watchdog(self):
        if self.mission_state not in self.ACTIVE_STATES:
            return
        now = self.now()
        if now < self.last_status_time:
            self.last_status_time = self.search_start_time = now
            self.last_found_time = self.last_depth_valid_time = 0.0
            self.stop()
        elif now - self.last_status_time > float(self.get_parameter('lost_timeout').value):
            if self.last_found_time > 0.0 and (now - self.last_found_time) <= float(self.get_parameter('detection_hold_sec').value):
                self.hold_or_align(self.last_direction)
            else:
                self.search()

    def search(self):
        twist = Twist()
        if not self.as_bool(self.get_parameter('enable_search_spin').value):
            self.cmd_pub.publish(twist)
            return

        elapsed = self.now() - self.search_start_time
        turn_interval = float(self.get_parameter('search_turn_interval').value)
        forward_interval = float(self.get_parameter('search_forward_interval').value)
        search_turn_speed = float(self.get_parameter('search_angular_speed').value)
        search_linear_speed = float(self.get_parameter('search_linear_speed').value)
        cycle = turn_interval + forward_interval

        if cycle <= 0:
            self.apply_turn(twist, search_turn_speed, 0.0)
        else:
            phase = elapsed % cycle
            if phase < turn_interval:
                self.apply_turn(twist, search_turn_speed, 0.0)
            else:
                twist.linear.x = search_linear_speed
        self.cmd_pub.publish(twist)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def hold_or_align(self, direction):
        twist = Twist()
        if direction == 'left':
            self.apply_turn(twist, float(self.get_parameter('align_turn_speed').value), 0.0)
        elif direction == 'right':
            self.apply_turn(twist, -float(self.get_parameter('align_turn_speed').value), 0.0)
        self.cmd_pub.publish(twist)

    def apply_turn(self, twist, angular_speed, linear_speed):
        if self.machine_type == 'JetRover_Acker':
            twist.linear.x = linear_speed if linear_speed > 0 else 0.05
            twist.angular.z = angular_speed
        else:
            twist.angular.z = angular_speed

    @staticmethod
    def as_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.lower() in ('1', 'true', 'yes', 'on')
        return bool(value)


def main():
    rclpy.init()
    node = VisualApproachController()
    try:
        rclpy.spin(node)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
