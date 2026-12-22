#!/usr/bin/env python3
"""Request HOME on the running exploration manager; never start a second Nav2."""
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = Node('request_home')
    client = node.create_client(Trigger, '/navigation/return_home')
    try:
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(
                'Frontier bridge unavailable: /navigation/return_home unavailable')
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 10
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise RuntimeError('HOME request timed out')
        result = future.result()
        if not result.success:
            raise RuntimeError(result.message)
        node.get_logger().info(result.message + '; completion: /navigation/state HOME_REACHED')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
