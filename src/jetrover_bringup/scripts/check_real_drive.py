#!/usr/bin/env python3
"""Read-only ROS graph and IMU/odometry capture. Never publishes motor commands."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python


def main():
    rclpy.init()
    node = Node('check_real_drive')
    samples = {}
    status = {}
    parameter_names = ['imu0', 'imu0_config', 'imu0_differential', 'imu0_relative',
                       'odom0', 'odom0_config', 'use_control', 'base_link_frame', 'world_frame']
    parameter_client = node.create_client(GetParameters, '/ekf_filter_node/get_parameters')
    parameter_future = None

    def capture(name, q, angular):
        value = samples.setdefault(name, dict(count=0, delta_yaw_rad=0.0))
        value.update(count=value['count'] + 1, angular_z=angular, received=time.monotonic())
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not math.isfinite(norm) or norm < 1e-6:
            value['orientation_valid'] = False
            return
        x, y, z, w = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
        angle = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        if 'last_yaw' in value:
            delta = angle - value['last_yaw']
            value['delta_yaw_rad'] += math.atan2(math.sin(delta), math.cos(delta))
        value.update(last_yaw=angle, orientation_valid=True)

    for topic in ('/odom', '/odom_raw'):
        node.create_subscription(Odometry, topic,
                                 lambda msg, name=topic: capture(
                                     name, msg.pose.pose.orientation, msg.twist.twist.angular.z),
                                 qos_profile_sensor_data)
    for topic in ('/imu', '/imu_corrected', '/ros_robot_controller/imu_raw'):
        node.create_subscription(Imu, topic,
                                 lambda msg, name=topic: capture(name, msg.orientation, msg.angular_velocity.z), qos_profile_sensor_data)

    def receive_status(msg):
        status.clear()
        status.update(json.loads(msg.data), received=time.monotonic())

    node.create_subscription(String, '/jetrover/hardware/drive_status', receive_status,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    print('15초 동안 읽기 전용으로 수집합니다. 이 도구는 주행 명령을 보내지 않습니다.', flush=True)
    start = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - start < 15.0:
            if parameter_future is None and parameter_client.service_is_ready():
                request = GetParameters.Request()
                request.names = parameter_names
                parameter_future = parameter_client.call_async(request)
            rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        topics = ('/controller/cmd_vel', '/cmd_vel', '/jetrover/hardware/cmd_vel',
                  '/jetrover/hardware/unused_app_cmd_vel', '/ros_robot_controller/set_motor')
        graph = {topic: dict(
            publishers=[p.node_name for p in node.get_publishers_info_by_topic(topic)],
            subscribers=[p.node_name for p in node.get_subscriptions_info_by_topic(topic)]) for topic in topics}
        errors = []
        private = graph['/jetrover/hardware/cmd_vel']
        if private['publishers'] != ['jetrover_drive_watchdog']:
            errors.append('private_velocity_publisher_not_exclusive')
        if 'odom_publisher' not in private['subscribers']:
            errors.append('driver_not_connected_to_watchdog')
        if any('odom_publisher' in graph[t]['subscribers'] for t in ('/controller/cmd_vel', '/cmd_vel')):
            errors.append('unguarded_driver_velocity_subscription')
        if graph['/jetrover/hardware/unused_app_cmd_vel']['publishers']:
            errors.append('unexpected_app_velocity_publisher')
        if any(p not in ('odom_publisher', 'jetrover_drive_watchdog')
               for p in graph['/ros_robot_controller/set_motor']['publishers']):
            errors.append('unexpected_motor_command_publisher')
        if not status or now - status.get('received', 0) > 1.0:
            errors.append('watchdog_status_missing_or_stale')
        elif status.get('fault'):
            errors.append('watchdog_fault:' + status['fault'])
        elif any(abs(v) > 1e-6 for v in status.get('output', [])):
            errors.append('motion_is_active_during_passive_check')
        for topic in ('/odom', '/imu'):
            if topic not in samples or now - samples[topic]['received'] > 0.5:
                errors.append('missing_or_stale_sensor:' + topic)
        if samples.get('/imu') and not samples['/imu'].get('orientation_valid'):
            errors.append('invalid_filtered_imu_orientation')
        parameters = {}
        if parameter_future is not None and parameter_future.done():
            try:
                parameters = dict(zip(parameter_names,
                                      [parameter_value_to_python(v) for v in parameter_future.result().values]))
            except Exception as exc:
                parameters = dict(error=str(exc))
        print(json.dumps(dict(graph=graph, watchdog=status, sensors=samples,
                              ekf_parameters=parameters, graph_and_freshness_passed=not errors, errors=errors), ensure_ascii=False, indent=2))
        print('정지 경로 검사 결과이며 실제 정지 동작이나 회전 피드백 검증 완료를 뜻하지 않습니다.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
