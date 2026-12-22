"""Request return on the SAME online SLAM session and navigation stack."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='jetrover_navigation', executable='request_home', output='screen')
    ])
