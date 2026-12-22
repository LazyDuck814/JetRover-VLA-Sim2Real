#!/usr/bin/python3
"""Read-only runtime configuration and velocity audit. Never publishes commands."""
import argparse
import math
import time
import json

import rclpy
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=10.0)
    args, ros_args = parser.parse_known_args()
    if not 1 <= args.seconds <= 60:
        parser.error('--seconds must be between 1 and 60')
    rclpy.init(args=ros_args)
    node = rclpy.create_node('jetrover_navigation_check')
    specs = {
        'planner_server': ['GridBased.plugin', 'GridBased.allow_reverse_expansion', 'GridBased.lattice_filepath'],
        'controller_server': ['FollowPath.plugin', 'FollowPath.allow_reversing',
                              'FollowPath.use_rotate_to_heading', 'FollowPath.use_collision_detection',
                              'FollowPath.desired_linear_vel', 'FollowPath.rotate_to_heading_angular_vel',
                              'FollowPath.max_angular_accel', 'controller_frequency'],
        'velocity_smoother': ['max_velocity', 'min_velocity', 'scale_velocities'],
        'bt_navigator': ['navigators', 'default_nav_to_pose_bt_xml'],
    }
    pending = []
    for name, keys in specs.items():
        client = node.create_client(GetParameters, f'/{name}/get_parameters')
        if client.wait_for_service(timeout_sec=1.0):
            pending.append((name, keys, client.call_async(GetParameters.Request(names=keys))))
        else:
            print(f'[설정 없음] /{name}: 서비스 응답 없음', flush=True)
    deadline = time.monotonic() + 5
    while any(not f.done() for _, _, f in pending) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for name, keys, future in pending:
        if not future.done() or future.exception():
            print(f'[설정 오류] /{name}: 조회 시간 초과 또는 서비스 오류')
            continue
        values = dict(zip(keys, [parameter_value_to_python(v) for v in future.result().values]))
        print(f'[실행 설정] /{name}: {json.dumps(values, ensure_ascii=False)}', flush=True)

    states = []
    for name in specs:
        client = node.create_client(GetState, f'/{name}/get_state')
        states.append((name, client, client.call_async(GetState.Request())))
    deadline = time.monotonic() + 5
    while any(not f.done() for _, _, f in states) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for name, client, future in states:
        state = future.result().current_state if future.done() and not future.exception() else None
        label = state.label if state else '응답 없음'
        print(f'[활성 상태] /{name}: {label}', flush=True)
        if state and state.id != 3:
            print(f'[주행 준비 안 됨] /{name}가 active 상태가 아닙니다.', flush=True)

    topics = ['/navigation/cmd_vel_raw', '/jetrover_bringup/navigation_velocity', '/cmd_vel']
    stats = {t: {'count': 0, 'min_vx': None, 'max_vx': None, 'max_abs_wz': 0.0} for t in topics}

    def velocity(msg, topic):
        s = stats[topic]
        x, z = msg.linear.x, msg.angular.z
        s['count'] += 1
        s['min_vx'] = x if s['min_vx'] is None else min(s['min_vx'], x)
        s['max_vx'] = x if s['max_vx'] is None else max(s['max_vx'], x)
        s['max_abs_wz'] = max(s['max_abs_wz'], abs(z))
    for topic in topics:
        node.create_subscription(Twist, topic, lambda m,
                                 t=topic: velocity(m, t), qos_profile_sensor_data)
    odom = []

    def observed(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        odom.append((p.x, p.y, yaw))
    node.create_subscription(Odometry, '/odom', observed, qos_profile_sensor_data)
    paths = {'messages': 0, 'poses': 0}

    def path_seen(msg):
        paths.update(messages=paths['messages'] + 1, poses=len(msg.poses))
    node.create_subscription(Path, '/plan', path_seen, qos_profile_sensor_data)
    print(f'[측정] {args.seconds:g}초 동안 읽기만 합니다. 주행 명령은 보내지 않습니다.', flush=True)
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for topic, values in stats.items():
        print(f'[속도] {topic}: {json.dumps(values)}')
    if odom:
        distance = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(odom, odom[1:]))
        turn = sum(abs(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))
                   for a, b in zip(odom, odom[1:]))
        print(f'[실제 odom] 수신={len(odom)}, 누적이동={distance:.3f}m, 누적회전={turn:.3f}rad')
    else:
        print('[실제 odom] 수신 없음')
    print(f'[경로 /plan] 새 메시지={paths["messages"]}, 마지막 경로 점={paths["poses"]}; 유효 경로 유지 중이면 새 메시지가 없을 수 있습니다.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
