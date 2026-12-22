#!/usr/bin/env python3
"""Read-only command/odometry and ROS graph diagnostics; never publishes commands."""
import json
import math
import time
import os
from pathlib import Path


def grid_patch(msg, pose, radius=.6):
    """Retain exact grid origin plus a bounded robot-neighbourhood sample."""
    i = msg.info
    p = i.origin.position
    q = i.origin.orientation
    angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    dx, dy = pose[0] - p.x, pose[1] - p.y
    x = (math.cos(angle) * dx + math.sin(angle) * dy) / i.resolution
    y = (-math.sin(angle) * dx + math.cos(angle) * dy) / i.resolution
    cx, cy = math.floor(x), math.floor(y)
    n = min(30, math.ceil(radius / i.resolution))
    x0, x1 = max(0, cx - n), min(i.width, cx + n + 1)
    y0, y1 = max(0, cy - n), min(i.height, cy + n + 1)
    return dict(frame=msg.header.frame_id, stamp=dict(sec=msg.header.stamp.sec, nanosec=msg.header.stamp.nanosec),
                width=i.width, height=i.height, resolution=i.resolution, origin=[
                    p.x, p.y, p.z, q.x, q.y, q.z, q.w],
                robot_pose=list(pose), robot_grid_continuous=[x, y], center_cost=(int(msg.data[cy * i.width + cx])
                                                                                  if 0 <= cx < i.width and 0 <= cy < i.height else None),
                patch=dict(x0=x0, y0=y0, width=max(0, x1 - x0), height=max(0, y1 - y0),
                           data=[int(msg.data[row * i.width + col]) for row in range(y0, y1) for col in range(x0, x1)]))


class MotionWindow:
    def __init__(self): self.reset()

    def reset(self):
        self.last = None
        self.start = None
        self.distance = self.rotation = 0.
        self.expected_distance = self.expected_rotation = 0.

    def update(self, now, pose, command):
        if self.last is None:
            self.last = (now, pose)
            self.start = now
            return None
        previous, point = self.last
        dt = now - previous
        self.last = (now, pose)
        if dt <= 0 or dt > 1.:
            if dt < 0 or dt > 1.:
                self.reset()
            return None
        self.distance += math.hypot(pose[0] - point[0], pose[1] - point[1])
        self.rotation += abs(math.atan2(math.sin(pose[2] - point[2]), math.cos(pose[2] - point[2])))
        self.expected_distance += abs(command[0]) * dt
        self.expected_rotation += abs(command[1]) * dt
        if now - self.start < 5.:
            return None
        evidence = dict(window_seconds=now - self.start, commanded_distance_m=self.expected_distance,
                        commanded_rotation_rad=self.expected_rotation, odom_distance_m=self.distance,
                        odom_rotation_rad=self.rotation)
        stalled = (self.expected_distance >= .05 or self.expected_rotation >=
                   .2) and self.distance < .005 and self.rotation < .01
        self.reset()
        return evidence if stalled else None


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry, OccupancyGrid
    from tf2_ros import Buffer, TransformListener, TransformException
    from rclpy.time import Time
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    from std_msgs.msg import String
    rclpy.init()

    class Diagnostics(Node):
        def __init__(self):
            super().__init__('jetrover_runtime_diagnostics')
            defaults = dict(cmd_vel_topic='/cmd_vel', odom_topic='/odom', source_topic='/mission/velocity_source',
                            nav_velocity_topic='/jetrover_bringup/navigation_velocity',
                            approach_velocity_topic='/jetrover_bringup/approach_velocity', arm_command_topic='/arm_joint_commands',
                            base_frame='base_link', evidence_path='')
            self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
            self.window = MotionWindow()
            self.command = (0., 0.)
            self.pose = None
            self.command_wall = self.odom_wall = 0.
            self.mode = 'hold'
            self.last_graph = 0.
            self.last_warning = {}
            self.duplicates = set()
            self.create_subscription(Twist, self.p['cmd_vel_topic'], self.cmd, 10)
            self.create_subscription(
                Odometry, self.p['odom_topic'], self.odom, qos_profile_sensor_data)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, self.p['source_topic'], self.source, qos)
            self.tf = Buffer(node=self)
            self.listener = TransformListener(self.tf, self)
            self.grids = {}
            self.grid_wall = {}
            self.first_snapshot = None
            self.parameter_specs = {
                '/global_costmap/global_costmap': ['inflation_layer.inflation_radius', 'inflation_layer.cost_scaling_factor'],
                '/planner_server': ['GridBased.allow_unknown', 'GridBased.cost_penalty'],
                '/controller_server': ['FollowPath.lookahead_time', 'FollowPath.desired_linear_vel', 'failure_tolerance'],
                '/bt_navigator': ['default_nav_to_pose_bt_xml']}
            self.parameter_clients = {name: self.create_client(
                GetParameters, name + '/get_parameters') for name in self.parameter_specs}
            self.parameter_pending = {}
            self.parameter_values = {}
            for topic, key, profile in (('/map', 'map', qos), ('/global_costmap/costmap', 'global_costmap', 10),
                                        ('/local_costmap/costmap', 'local_costmap', 10)):
                self.create_subscription(OccupancyGrid, topic, lambda m,
                                         k=key: self.grid(m, k), profile)
            self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def cmd(self, msg):
            self.command = (msg.linear.x, msg.angular.z)
            self.command_wall = time.monotonic()

        def grid(self, msg, key):
            if msg.info.resolution > 0 and len(msg.data) == msg.info.width * msg.info.height:
                self.grids[key] = msg
                self.grid_wall[key] = time.monotonic()

        def snapshot(self):
            if not self.p['evidence_path']:
                return
            result = dict(sim_ns=self.get_clock().now().nanoseconds, mode=self.mode, grids={},
                          parameters=dict(self.parameter_values))
            for key, msg in self.grids.items():
                try:
                    t = self.tf.lookup_transform(msg.header.frame_id, self.p['base_frame'], Time())
                    p = t.transform.translation
                    q = t.transform.rotation
                    pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                            1 - 2 * (q.y * q.y + q.z * q.z)))
                    result['grids'][key] = dict(**grid_patch(msg, pose), age_wall_s=time.monotonic() - self.grid_wall[key],
                                                tf_stamp=dict(sec=t.header.stamp.sec, nanosec=t.header.stamp.nanosec))
                except (TransformException, ValueError) as exc:
                    result['grids'][key] = dict(error=str(exc))
            if self.first_snapshot is None and all('center_cost' in result['grids'].get(k, {})
                                                   for k in ('map', 'global_costmap', 'local_costmap')):
                self.first_snapshot = result
            payload = dict(initial=self.first_snapshot, latest=result)
            path = Path(self.p['evidence_path'])
            try:
                tmp = path.with_suffix('.tmp')
                tmp.write_text(json.dumps(payload), encoding='utf-8')
                os.replace(tmp, path)
            except OSError as exc:
                self.warn('DIAGNOSTICS_WRITE_FAILED', dict(reason=str(exc)))

        def parameters(self):
            now = time.monotonic()
            for name, (future, started) in list(self.parameter_pending.items()):
                if future.done():
                    try:
                        values = [parameter_value_to_python(v) for v in future.result().values]
                        self.parameter_values[name] = dict(values=dict(zip(self.parameter_specs[name], values)),
                                                           sim_ns=self.get_clock().now().nanoseconds)
                    except Exception as exc:
                        self.parameter_values[name] = dict(error=str(exc))
                    del self.parameter_pending[name]
                elif now - started > 10.:
                    future.cancel()
                    del self.parameter_pending[name]
            for name, client in self.parameter_clients.items():
                if name not in self.parameter_pending and client.service_is_ready():
                    self.parameter_pending[name] = (client.call_async(
                        GetParameters.Request(names=self.parameter_specs[name])), now)

        def source(self, msg):
            if self.mode != msg.data:
                self.window.reset()
            self.mode = msg.data

        def odom(self, msg):
            p = msg.pose.pose
            q = p.orientation
            self.pose = (p.position.x, p.position.y, math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            self.odom_wall = time.monotonic()

        def warn(self, kind, evidence):
            now = time.monotonic()
            if now - self.last_warning.get(kind, -math.inf) < 30.:
                return
            self.last_warning[kind] = now
            self.get_logger().warning(f'[{kind}] ' + json.dumps(evidence, ensure_ascii=False))

        def graph(self):
            issues = []
            for key in ('cmd_vel_topic', 'nav_velocity_topic', 'approach_velocity_topic', 'arm_command_topic'):
                topic = self.p[key]
                publishers = self.get_publishers_info_by_topic(topic)
                if len(publishers) > 1:
                    issues.append(dict(topic=topic, publishers=[
                                  dict(name=p.node_name, namespace=p.node_namespace) for p in publishers]))
            names = {}
            owned = {'jetrover_mission_manager', 'mission_velocity_gate', 'jetrover_detector', 'frontier_explorer',
                     'frontier_bridge', 'controller_server', 'planner_server', 'velocity_smoother', 'jetrover_real_arm_adapter'}
            for name, namespace in self.get_node_names_and_namespaces():
                if name in owned:
                    names[(name, namespace)] = names.get((name, namespace), 0) + 1
            for (name, namespace), count in names.items():
                if count > 1:
                    issues.append(dict(node=name, namespace=namespace, count=count))
            current = {json.dumps(v, sort_keys=True) for v in issues}
            if issues:
                self.warn('DUPLICATE_CONTROL', dict(issues=issues, action='warning_only'))
            elif self.duplicates:
                self.get_logger().info('[DUPLICATE_CONTROL_CLEARED] 중복 제어 연결 해소')
            self.duplicates = current

        def tick(self):
            wall = time.monotonic()
            if wall - self.last_graph >= 5.:
                self.last_graph = wall
                self.graph()
                self.snapshot()
                self.parameters()
            if self.mode not in ('navigation', 'approach') or self.pose is None or wall - self.odom_wall > 2 or wall - self.command_wall > 2:
                self.window.reset()
                return
            if not all(math.isfinite(v) for v in (*self.pose, *self.command)):
                self.window.reset()
                return
            result = self.window.update(
                self.get_clock().now().nanoseconds * 1e-9, self.pose, self.command)
            if result:
                self.warn('MOTION_NO_PROGRESS', dict(mode=self.mode, **result, action='warning_only'))
    node = Diagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
