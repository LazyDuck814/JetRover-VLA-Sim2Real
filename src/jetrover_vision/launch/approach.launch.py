"""YOLO26 detection and optional base-only approach. No grasp execution."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('jetrover_vision')
    defaults = {
        'vision_python': '/usr/bin/python3',
        'model_path': os.path.join(share, 'weights', 'best.pt'),
        'detector_params': os.path.join(share, 'config', 'yolo26_isaac.yaml'),
        'device': 'cpu',
        'use_sim_time': 'true',
        'start_detector': 'true',
        'execute': 'false',
        'status_topic': '/vision/target_status',
        'cmd_vel_topic': '/cmd_vel',
        'target_x': '0.25', 'center_margin': '0.02',
        'turn_speed': '1.0', 'forward_speed': '0.08',
        'linear_accel': '0.2', 'angular_accel': '3.0',
    }
    detector = Node(
        package='jetrover_vision', executable='detect_yolo26', name='jetrover_detector',
        prefix=[LaunchConfiguration('vision_python')], output='screen',
        condition=IfCondition(LaunchConfiguration('start_detector')),
        parameters=[LaunchConfiguration('detector_params'), {
            'model_path': LaunchConfiguration('model_path'),
            'device': ParameterValue(LaunchConfiguration('device'), value_type=str),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }], remappings=[('/vision/target_status', LaunchConfiguration('status_topic'))])
    arguments = []
    for key in ('status_topic', 'cmd_vel_topic', 'target_x', 'center_margin',
                'turn_speed', 'forward_speed', 'linear_accel', 'angular_accel'):
        arguments.extend(['--' + key.replace('_', '-'), LaunchConfiguration(key)])
    approach = Node(
        package='jetrover_vision', executable='align_target', output='screen',
        condition=IfCondition(LaunchConfiguration('execute')),
        arguments=arguments + ['--use-sim-time', LaunchConfiguration('use_sim_time')])
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        detector, approach,
    ])
