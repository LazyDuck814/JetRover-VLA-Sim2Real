#!/usr/bin/python3
"""Read-only map/costmap/TF capture for diagnosing NO_VALID_PATH."""
import json
import time
from pathlib import Path
from datetime import datetime, timezone
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('capture_navigation')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    rows = {}

    def grid(msg, key):
        p, q = msg.info.origin.position, msg.info.origin.orientation
        rows[key] = dict(frame=msg.header.frame_id, width=msg.info.width, height=msg.info.height,
                         resolution=msg.info.resolution, origin=[p.x, p.y, p.z, q.x, q.y, q.z, q.w], data=list(msg.data))
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', lambda m: grid(m, 'map'), transient)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                             lambda m: grid(m, 'global_costmap'), 10)
    node.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                             lambda m: grid(m, 'local_costmap'), 10)

    def goal(m):
        p, q = m.pose.position, m.pose.orientation
        rows['selected_frontier'] = dict(frame=m.header.frame_id, pose=[
                                         p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    node.create_subscription(PoseStamped, '/explore/selected_frontier', goal, 10)

    def plan(m):
        rows['plan'] = dict(frame=m.header.frame_id, points=[
                            [p.pose.position.x, p.pose.position.y] for p in m.poses])
    node.create_subscription(NavPath, '/plan', plan, 10)
    print('[수집] 15초 동안 지도·코스트맵·TF를 읽습니다. 주행 명령은 보내지 않습니다.', flush=True)
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        for name, frame in [('robot_map', 'map'), ('robot_odom', 'odom')]:
            try:
                t = buffer.lookup_transform(frame, 'base_link', Time(),
                                            timeout=Duration(seconds=0.))
                p, q = t.transform.translation, t.transform.rotation
                rows[name] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            except Exception:
                pass
    path = Path.home() / '.ros' / 'jetrover_navigation' / ('snapshot_' + \
                                                           datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rows), encoding='utf-8')
    for key in ('map', 'global_costmap', 'local_costmap'):
        m = rows.get(key)
        print(f'[{key}] ' + (f'{m["width"]}x{m["height"]}, frame={m["frame"]}' if m else '수신 없음'))
    print('[로봇 map 좌표] ' + str(rows.get('robot_map')))
    print('[저장] ' + str(path))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
