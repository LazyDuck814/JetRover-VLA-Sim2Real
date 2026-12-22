"""Main environment selector with console-only log filtering."""
from pathlib import Path
import shutil
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def setup(context):
    lib = Path(get_package_prefix('jetrover_bringup')) / 'lib/jetrover_bringup'
    ros2 = shutil.which('ros2')
    if not ros2:
        raise RuntimeError('ros2 not found; source /opt/ros/jazzy/setup.bash first')
    command = ['/usr/bin/python3', ros2, 'launch', 'jetrover_bringup', 'collect.launch.py']
    for key in ('environment', 'execute', 'gpu', 'config', 'checkpoint', 'port', 'server_host',
                'start_model_server', 'rviz', 'objects', 'detector_imgsz'):
        value = LaunchConfiguration(key).perform(context)
        if value:
            command.append(key + ':=' + value)
    quiet = LaunchConfiguration('quiet_logs').perform(context).lower()
    if quiet not in ('true', 'false'):
        raise ValueError('quiet_logs must be true or false')
    log_dir = LaunchConfiguration('diagnostics_dir').perform(context)
    if not log_dir:
        custom = LaunchConfiguration('config').perform(context)
        environment = LaunchConfiguration('environment').perform(context)
        config_path = Path(custom) if custom else Path(
            get_package_share_directory('jetrover_bringup')) / 'config' / f'{environment}.yaml'
        config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
        log_dir = str(Path(config['output_root']) / 'diagnostics')
    command = ['/usr/bin/python3', '-u', str(lib / 'console_filter'), '--raw-dir', log_dir,
               *(['--passthrough'] if quiet == 'false' else []), '--', *command]
    process = ExecuteProcess(cmd=command, output='screen')
    return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=[EmitEvent(event=Shutdown(reason='Mission launch exited'))])), process]


def generate_launch_description():
    defaults = {'environment': 'isaac', 'execute': 'false', 'gpu': '', 'config': '', 'checkpoint': '', 'port': '',
                'server_host': '', 'start_model_server': '', 'quiet_logs': 'true', 'diagnostics_dir': '',
                'rviz': '', 'objects': '', 'detector_imgsz': ''}
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()], OpaqueFunction(function=setup)])
