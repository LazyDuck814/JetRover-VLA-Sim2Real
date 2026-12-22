"""Standalone placement geometry check or one execution, no model server."""
from datetime import datetime, timezone
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def setup(context):
    share = Path(get_package_share_directory('jetrover_manipulation'))
    config = yaml.safe_load((share / 'config/isaac.yaml').read_text(encoding='utf-8'))
    placement = yaml.safe_load(Path(LaunchConfiguration(
        'calibration').perform(context)).read_text(encoding='utf-8'))
    placement.update({key: config[key] for key in ('ros_joint_names',
                     'joint_topic', 'command_topic', 'clock_topic')})
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    folder = Path(LaunchConfiguration('output').perform(context)).expanduser() / ('place_' + stamp)
    folder.mkdir(parents=True, exist_ok=False)
    path = folder / 'config.yaml'
    path.write_text(yaml.safe_dump(placement), encoding='utf-8')
    cmd = [LaunchConfiguration('ros_python').perform(context), '-u',
           str(Path(get_package_prefix('jetrover_manipulation')) / \
               'lib/jetrover_manipulation/place_client'),
           '--config', str(path), '--output', str(folder / 'place.jsonl')]
    execute = LaunchConfiguration('execute').perform(context).lower()
    if execute not in ('true', 'false'):
        raise ValueError('execute must be true or false')
    if execute == 'true':
        cmd.append('--execute')
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    share = Path(get_package_share_directory('jetrover_manipulation'))
    defaults = {'execute': 'false', 'ros_python': '/usr/bin/python3',
                'calibration': str(share / 'config/placement.yaml'),
                'output': '~/.ros/jetrover_manipulation'}
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
                              OpaqueFunction(function=setup)])
