"""Real entry point using manufacturer servo adapter."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('jetrover_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share / 'config/real.yaml')),
        DeclareLaunchArgument('objects', default_value=''),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/collect.launch.py')),
                                 launch_arguments={'config': LaunchConfiguration('config'),
                                                   'objects': LaunchConfiguration('objects'),
                                                   'environment': 'real'}.items())])
