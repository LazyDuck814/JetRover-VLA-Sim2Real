#!/usr/bin/env python3
"""Passive wall-time-bounded ROS check; never publishes motion commands.

Success checks data arrival, basic values, and TF availability, not map accuracy.
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20.0)
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--raw-scan-topic', default='/scan_raw')
    parser.add_argument('--map-topic', default='/map')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--odom-frame', default='odom')
    parser.add_argument('--base-frame', default='base_link')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    rclpy.init(args=[])
    node = Node('jetrover_slam_check')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    data = {'clock_messages': 0, 'scan_messages': 0, 'map_messages': 0,
            'clock_backward': False, 'tf_at_scan_seen': False}
    latest = {}
    sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def clock_cb(msg):
        stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
        if 'clock_last' in data and stamp < data['clock_last']:
            data['clock_backward'] = True
        data.setdefault('clock_first', stamp)
        data['clock_last'] = stamp
        data['clock_messages'] += 1

    def scan_cb(msg):
        data['scan_messages'] += 1
        latest['scan'] = msg

    def map_cb(msg):
        data['map_messages'] += 1
        latest['map'] = msg

    def raw_cb(msg):
        data['raw_scan_messages'] = data.get('raw_scan_messages', 0) + 1

    subscriptions = [node.create_subscription(Clock, '/clock', clock_cb, sensor_qos),
                     node.create_subscription(LaserScan, args.raw_scan_topic, raw_cb, sensor_qos),
                     node.create_subscription(LaserScan, args.scan_topic, scan_cb, sensor_qos),
                     node.create_subscription(OccupancyGrid, args.map_topic, map_cb, map_qos)]
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            scan = latest.get('scan')
            if scan and scan.header.frame_id:
                stamp = Time.from_msg(scan.header.stamp)
                if stamp.nanoseconds > 0:
                    try:
                        buffer.lookup_transform(args.odom_frame, args.base_frame, stamp)
                        buffer.lookup_transform(args.base_frame, scan.header.frame_id, stamp)
                        data['tf_at_scan_seen'] = True
                    except TransformException:
                        pass
        checks = {
            'clock_advances': data.get('clock_last', 0) > data.get('clock_first', 0),
            'clock_no_reset_during_check': not data['clock_backward'],
            'scan_stream': data['scan_messages'] >= 2,
            'raw_scan_stream': data.get('raw_scan_messages', 0) >= 2,
            'tf_at_scan_timestamp': data['tf_at_scan_seen'],
        }
        scan = latest.get('scan')
        checks['scan_has_valid_returns'] = bool(scan and any(
            math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges))
        if scan:
            data['scan'] = {'frame': scan.header.frame_id, 'samples': len(scan.ranges),
                            'range_min': scan.range_min, 'range_max': scan.range_max}
            stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
            data['scan_clock_delta_s'] = data.get('clock_last', 0) - stamp
        rear = [] if scan is None else [r for i, r in enumerate(scan.ranges)
                                        if -1.6 < math.remainder(scan.angle_min + i * scan.angle_increment, 2 * math.pi) < 1.6]
        checks['rear_sector_is_nan'] = bool(rear) and all(math.isnan(r) for r in rear)
        checks['scan_frame_is_lidar_frame'] = bool(scan and scan.header.frame_id == 'lidar_frame')
        checks['scan_time_near_clock'] = bool(scan and abs(data['scan_clock_delta_s']) < 1.0)
        grid = latest.get('map')
        checks['map_has_known_cells'] = bool(grid and grid.info.width > 0 and grid.info.height > 0
                                             and len(grid.data) == grid.info.width * grid.info.height and any(v >= 0 for v in grid.data))
        checks['map_frame_matches'] = bool(grid and grid.header.frame_id == args.map_frame)
        if grid:
            data['map'] = {'frame': grid.header.frame_id, 'width': grid.info.width,
                           'height': grid.info.height, 'resolution': grid.info.resolution}
        try:
            buffer.lookup_transform(args.map_frame, args.odom_frame, Time())
            checks['map_to_odom_available'] = True
        except TransformException:
            checks['map_to_odom_available'] = False
        data['checks'] = checks
        data['passed'] = all(checks.values())
        data['scope'] = 'DATA_AND_TF_SMOKE_CHECK_NOT_MAPPING_ACCURACY'
        print(json.dumps(data, indent=2))
        return 0 if data['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
