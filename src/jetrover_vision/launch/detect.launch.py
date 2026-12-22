from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('jetrover_vision')) / 'config' / 'yolo26_isaac.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value=str(
            config.parent.parent / 'weights' / 'best.pt')),
        DeclareLaunchArgument('target_class', default_value='redblock'),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('use_depth', default_value='true'),
        Node(package='jetrover_vision', executable='detect_yolo26', name='jetrover_detector',
             output='screen', parameters=[str(config), {
                 'model_path': LaunchConfiguration('model_path'),
                 'target_class': LaunchConfiguration('target_class'),
                 'device': ParameterValue(LaunchConfiguration('device'), value_type=str),
                 'use_depth': ParameterValue(LaunchConfiguration('use_depth'), value_type=bool),
             }]),
    ])
