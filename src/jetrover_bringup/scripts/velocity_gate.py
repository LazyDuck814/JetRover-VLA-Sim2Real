#!/usr/bin/env python3
"""Single final Twist publisher; separate navigation and approach inputs."""
import time
import signal
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from mission_core import VelocitySelection


class Gate(Node):
    def __init__(self):
        super().__init__('mission_velocity_gate')
        values = {'output_topic': '/cmd_vel', 'navigation_topic': '/jetrover_bringup/navigation_velocity',
                  'approach_topic': '/jetrover_bringup/approach_velocity',
                  'source_topic': '/mission/velocity_source', 'timeout': 2.0}
        p = {k: self.declare_parameter(k, v).value for k, v in values.items()}
        self.get_logger().info(
            '[VELOCITY ROUTER] Navigation/approach selection only; collision checking is handled by Nav2')
        self.selection = VelocitySelection(p['timeout'])
        self.sim = self.get_parameter('use_sim_time').value
        self.pub = self.create_publisher(Twist, p['output_topic'], 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, p['source_topic'], self.select, qos)
        for name in ('navigation', 'approach'):
            self.create_subscription(Twist, p[name + '_topic'],
                                     lambda msg, source=name: self.receive(source, msg),
                                     1 if name == 'approach' else 10)
        self.timer = self.create_timer(.05, self.tick, clock=Clock(
            clock_type=ClockType.STEADY_TIME))

    def select(self, msg):
        self.selection.select(msg.data, time.monotonic())
        if self.selection.mode == 'hold':
            self.pub.publish(Twist())

    def receive(self, source, msg):
        now = time.monotonic()
        selected_approach = source == self.selection.mode == 'approach'
        previous = self.selection.output(now) if selected_approach else None
        self.selection.receive(source, msg, now)
        if selected_approach and self.sim:
            # Short steering corrections can start and end between 20 Hz heartbeats.
            if previous != msg:
                self.tick()
        elif previous is not None and self.is_moving(previous) and not self.is_moving(msg):
            self.tick()

    @staticmethod
    def is_moving(msg):
        return bool(msg.linear.x or msg.linear.y or msg.angular.z)

    def tick(self):
        self.pub.publish(self.selection.output(time.monotonic()) or Twist())


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Gate()

    def stop(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.timer.cancel()
        try:
            if rclpy.ok():
                for _ in range(6):
                    node.pub.publish(Twist())
                    time.sleep(0.05)
                node.pub.wait_for_all_acked(Duration(seconds=0.2))
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
