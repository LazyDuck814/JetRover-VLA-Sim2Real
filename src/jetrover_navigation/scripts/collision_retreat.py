#!/usr/bin/python3
"""Isaac-only BackUp action that can separate a front footprint overlap."""
import json
import math
from pathlib import Path
from threading import Lock
from time import monotonic, sleep

from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from recovery_clearance import reverse_clear


MAX_DISTANCE = .15
MAX_SPEED = .08
STOP_MARGIN = .03  # The velocity smoother decelerates at .2 m/s².


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class CollisionRetreat(Node):
    def __init__(self, bounds):
        super().__init__('collision_retreat')
        self.bounds = bounds
        self.latest_grid = None
        self.lock = Lock()
        self.busy = False
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.velocity = self.create_publisher(Twist, '/navigation/cmd_vel_raw', 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.receive_grid, 10)
        self.action = ActionServer(self, BackUp, 'collision_retreat', self.execute,
                                   callback_group=ReentrantCallbackGroup(), goal_callback=self.accept,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT)

    def receive_grid(self, grid):
        self.latest_grid = grid, monotonic()

    def accept(self, request):
        distance, speed = abs(request.target.x), abs(request.speed)
        if not (0 < distance <= MAX_DISTANCE + 1e-5 and 0 < speed <= MAX_SPEED + 1e-5
                and request.target.y == request.target.z == 0):
            return GoalResponse.REJECT
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def fresh(self, stamp):
        seconds = (self.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds) / 1e9
        return -.1 <= seconds <= .65

    def get_pose(self):
        try:
            transform = self.buffer.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return None
        if not self.fresh(transform.header.stamp):
            return None
        p, q = transform.transform.translation, transform.transform.rotation
        return p.x, p.y, yaw(q)

    def safe_to_reverse(self, pose, distance):
        sample = self.latest_grid
        if sample is None:
            return False
        grid, received = sample
        info = grid.info
        if (grid.header.frame_id != 'odom' or not self.fresh(grid.header.stamp)
                or monotonic() - received > 4.0 or abs(yaw(info.origin.orientation)) > 1e-6
                or not (info.resolution > 0 and len(grid.data) == info.width * info.height)):
            return False
        origin = info.origin.position
        return reverse_clear((grid.data, info.width, info.height, info.resolution, origin.x, origin.y),
                             pose, self.bounds, distance, STOP_MARGIN)

    def retreat(self, handle, started):
        result = BackUp.Result
        request = handle.request
        distance, speed = abs(request.target.x), abs(request.speed)
        seconds = request.time_allowance.sec + request.time_allowance.nanosec / 1e9
        origin = self.get_pose()
        if origin is None:
            return result.TF_ERROR, 'Fresh odom pose unavailable'
        self.get_logger().info(f'[RETREAT] Checking a {distance:.2f} m reverse path')
        command = Twist()
        command.linear.x = -speed
        wall_deadline = monotonic() + 60.0
        while rclpy.ok() and not handle.is_cancel_requested:
            if (self.get_clock().now() - started).nanoseconds > seconds * 1e9 or monotonic() >= wall_deadline:
                return result.TIMEOUT, 'Retreat timed out'
            pose = self.get_pose()
            if pose is None:
                return result.TF_ERROR, 'Lost odom pose during retreat'
            dx, dy = pose[0] - origin[0], pose[1] - origin[1]
            c, s = math.cos(origin[2]), math.sin(origin[2])
            traveled = -(dx * c + dy * s)
            if abs(-dx * s + dy * c) > .04 or abs(math.remainder(pose[2] - origin[2], 2 * math.pi)) > .10:
                return result.COLLISION_AHEAD, 'Robot drifted out of the straight retreat'
            if traveled >= distance:
                return result.NONE, f'Retreated {traveled:.2f} m'
            if not self.safe_to_reverse(pose, distance - max(0., traveled)):
                return result.COLLISION_AHEAD, 'Rear clearance unavailable or local costmap stale'
            feedback = BackUp.Feedback()
            feedback.distance_traveled = max(0., traveled)
            handle.publish_feedback(feedback)
            self.velocity.publish(command)
            sleep(.05)
        return result.NONE, 'Retreat canceled'

    def execute(self, handle):
        result = BackUp.Result()
        started = self.get_clock().now()
        try:
            try:
                result.error_code, result.error_msg = self.retreat(handle, started)
            except Exception as exc:
                result.error_code, result.error_msg = result.UNKNOWN, str(exc)
            if rclpy.ok():
                self.velocity.publish(Twist())
            result.total_elapsed_time = (self.get_clock().now() - started).to_msg()
            if handle.is_cancel_requested:
                handle.canceled()
            elif result.error_code == result.NONE:
                handle.succeed()
            else:
                handle.abort()
            self.get_logger().info(f'[RETREAT] {result.error_msg}')
            return result
        finally:
            with self.lock:
                self.busy = False


def main():
    config = yaml.safe_load(Path(remove_ros_args()[1]).read_text(encoding='utf-8'))
    local = config['local_costmap']['local_costmap']['ros__parameters']
    x, y = zip(*json.loads(local['footprint']))
    padding = local['footprint_padding']
    bounds = min(x) - padding, max(x) + padding, min(y) - padding, max(y) + padding
    rclpy.init()
    node = CollisionRetreat(bounds)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
