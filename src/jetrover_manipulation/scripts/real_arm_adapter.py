#!/usr/bin/env python3
"""Model JointState radians <-> manufacturer ServosPosition and measured bus feedback."""
import argparse, time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from servo_controller_msgs.msg import ServosPosition, ServoPosition
from ros_robot_controller_msgs.msg import GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
from servo_mapping import NAMES, IDS, joint_angle_to_pulse, model_to_pulse, pulse_to_model


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config', required=True)
    args, ros = p.parse_known_args()
    c = yaml.safe_load(Path(args.config).read_text(encoding='utf-8'))
    rclpy.init(args=ros)

    class Adapter(Node):
        def __init__(self):
            super().__init__('jetrover_real_arm_adapter')
            self.pending = None
            self.feedback_wall = 0.
            self.pub = self.create_publisher(ServosPosition, c['servo_topic'], 10)
            self.states = self.create_publisher(JointState, c['state_topic'], 10)
            self.clock_pub = self.create_publisher(Clock, c['clock_topic'], 10)
            self.client = self.create_client(GetBusServoState, c['feedback_service'])
            self.create_subscription(JointState, c['command_topic'], self.command, 10)
            self.create_timer(c['feedback_period'], self.poll)
            self.create_timer(1 / 60, self.clock)

        def clock(self):
            msg = Clock()
            msg.clock = self.get_clock().now().to_msg()
            self.clock_pub.publish(msg)

        def command(self, msg):
            if time.monotonic() - self.feedback_wall > 1.0:
                self.get_logger().error('Measured servo feedback stale; command not forwarded')
                return
            try:
                if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                    raise ValueError('Invalid joint names')
                values = dict(zip(msg.name, msg.position))
                if set(values) == {'joint4'}:
                    commands = [(IDS[NAMES.index('joint4')], joint_angle_to_pulse(values['joint4']))]
                else:
                    commands = zip(IDS, model_to_pulse([values[n] for n in NAMES], c))
                out = ServosPosition()
                out.duration = float(c['command_duration'])
                out.position_unit = 'pulse'
                for servo_id, pulse in commands:
                    v = ServoPosition()
                    v.id = servo_id
                    v.position = float(pulse)
                    out.position.append(v)
                self.pub.publish(out)
            except (KeyError, ValueError) as exc:
                self.get_logger().error(str(exc))

        def poll(self):
            if self.pending is not None:
                if time.monotonic() - self.request_time < 1.0:
                    return
                self.client.remove_pending_request(self.pending)
                self.pending = None
                self.feedback_wall = 0.
            if not self.client.service_is_ready():
                return
            # Read the servo bus only when feedback is requested.
            if not self.states.get_subscription_count():
                self.feedback_wall = 0.
                return
            req = GetBusServoState.Request()
            for servo_id in IDS:
                item = GetBusServoCmd()
                item.id = servo_id
                item.get_position = 1
                req.cmd.append(item)
            self.request_time = time.monotonic()
            self.pending = self.client.call_async(req)
            self.pending.add_done_callback(self.feedback)

        def feedback(self, future):
            if future is not self.pending:
                return
            self.pending = None
            try:
                reply = future.result()
                if not reply.success or len(reply.state) != len(IDS):
                    raise ValueError('Servo service did not return all requested entries')
                missing = [servo_id for servo_id, value in zip(IDS, reply.state)
                           if len(value.position) != 1 or not 0 <= value.position[0] <= 1000]
                if missing:
                    raise ValueError(
                        f'Missing or invalid measured positions for servo IDs {missing}')
                q = pulse_to_model([v.position[0] for v in reply.state], c)
                out = JointState()
                out.name = NAMES
                out.position = q
                out.header.stamp = self.get_clock().now().to_msg()
                self.states.publish(out)
                self.feedback_wall = time.monotonic()
            except Exception as exc:
                # Keep the last complete measurement only until the existing
                # one-second command deadline. A partial reply cannot renew it.
                self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
    node = Adapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
