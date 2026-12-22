#!/usr/bin/env python3
"""A1 rear-sector masking; pure helpers are testable without ROS.

Hiwonder's exclusion angles, with angle wrapping independent of scan layout.
NaN denotes unobserved/invalid, never an obstacle-free ray.
"""
import copy
import math


def masked_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                  lower_angle=-1.6, upper_angle=1.6):
    metadata = (angle_min, angle_increment, range_min, range_max, lower_angle, upper_angle)
    if not all(math.isfinite(x) for x in metadata):
        raise ValueError('nonfinite scan metadata')
    if angle_increment == 0 or not 0 <= range_min < range_max:
        raise ValueError('invalid angle increment or range limits')
    if not -math.pi <= lower_angle < upper_angle <= math.pi:
        raise ValueError('exclusion bounds must satisfy -pi <= lower < upper <= pi')
    output = []
    for i, distance in enumerate(ranges):
        angle = math.remainder(angle_min + i * angle_increment, 2 * math.pi)
        excluded = lower_angle < angle < upper_angle
        valid = math.isfinite(distance) and range_min <= distance <= range_max
        output.append(distance if valid and not excluded else float('nan'))
    return output


def filter_scan(msg, expected_frame, lower_angle, upper_angle):
    if msg.header.frame_id != expected_frame:
        raise ValueError('unexpected scan frame: ' + msg.header.frame_id)
    if not msg.ranges:
        raise ValueError('empty scan')
    if not math.isfinite(msg.scan_time) or msg.scan_time < 0:
        raise ValueError('invalid scan_time')
    if not math.isfinite(msg.angle_max) or abs(
        msg.angle_min + (len(msg.ranges) - 1) * msg.angle_increment - msg.angle_max
    ) > max(abs(msg.angle_increment) * 0.1, 1e-5):
        raise ValueError('angle metadata does not match sample count')
    result = copy.deepcopy(msg)
    # RTX may emit +inf here. Unknown ray timing is represented as a snapshot,
    # not reconstructed from scan_time: sorted angular bins need not be time order.
    if not math.isfinite(msg.time_increment) or msg.time_increment < 0:
        result.time_increment = 0.0
    result.ranges = masked_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, lower_angle, upper_angle)
    for i in range(min(len(result.intensities), len(result.ranges))):
        if math.isnan(result.ranges[i]):
            result.intensities[i] = 0.0
    return result


def main():
    import time
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanFilter(Node):
        def __init__(self):
            super().__init__('jetrover_scan_filter')
            self.frame = self.declare_parameter('expected_frame', 'lidar_frame').value
            self.lower = self.declare_parameter('lower_angle', -1.6).value
            self.upper = self.declare_parameter('upper_angle', 1.6).value
            masked_ranges([], 0., 1., 0.15, 6., self.lower, self.upper)
            if self.resolve_topic_name('scan_raw') == self.resolve_topic_name('scan'):
                raise ValueError('raw and filtered scan topics must differ')
            self.pub = self.create_publisher(LaserScan, 'scan', 10)
            self.sub = self.create_subscription(LaserScan, 'scan_raw', self.callback,
                                                qos_profile_sensor_data)
            self.last_warning = -float('inf')
            self.last_timing_warning = -float('inf')

        def callback(self, msg):
            try:
                result = filter_scan(msg, self.frame, self.lower, self.upper)
            except ValueError as exc:
                if time.monotonic() - self.last_warning >= 5.0:
                    self.get_logger().error('Scan dropped: ' + str(exc))
                    self.last_warning = time.monotonic()
                return
            if not math.isfinite(msg.time_increment) or msg.time_increment < 0:
                if time.monotonic() - self.last_timing_warning >= 5.0:
                    self.get_logger().warning(
                        'Invalid time_increment replaced with 0 on /scan; '
                        'snapshot approximation, no per-ray motion compensation.')
                    self.last_timing_warning = time.monotonic()
            self.pub.publish(result)

    rclpy.init()
    node = None
    try:
        node = ScanFilter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
