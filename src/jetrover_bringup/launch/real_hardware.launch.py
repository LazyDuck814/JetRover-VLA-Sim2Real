"""Start the physical robot's controller, camera and lidar in one terminal."""
import os
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    required = ('need_compile', 'DEPTH_CAMERA_TYPE', 'LIDAR_TYPE')
    missing = [name for name in required if not os.environ.get(name)]
    if missing:
        raise RuntimeError('Manufacturer environment variables are missing: ' + ', '.join(missing))

    config = Path(get_package_share_directory('jetrover_bringup')) / 'config/real.yaml'
    limits = yaml.safe_load(config.read_text(encoding='utf-8'))['motion']
    watchdog = Node(package='jetrover_bringup', executable='drive_watchdog',
                    prefix=['/usr/bin/python3'], output='screen', parameters=[dict(
                        max_linear_speed=limits['smoother_linear_speed'], max_angular_speed=limits['angular_speed'])])
    actions = [RegisterEventHandler(OnProcessExit(target_action=watchdog,
                                                  on_exit=[EmitEvent(event=Shutdown(reason='Hardware watchdog exited'))])), watchdog]
    for package, filename in (
        ('controller', 'controller.launch.py'),
        ('peripherals', 'depth_camera.launch.py'),
        ('peripherals', 'lidar.launch.py'),
    ):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        arguments = {'use_sim_time': 'false'}
        if filename == 'depth_camera.launch.py' and os.environ['DEPTH_CAMERA_TYPE'] == 'Dabai':
            # Use the device calibration for the selected DaBai stream profiles.
            # The vendor YAML is shared by color and IR and was recorded at 640x480.
            arguments.update(color_info_url='', ir_info_url='')
            arguments['enable_ldp'] = 'false'
        driver = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(),
        )
        if package == 'controller':
            # Only the hardware watchdog may feed the manufacturer's velocity input.
            driver = GroupAction(actions=[
                SetRemap(src='/controller/cmd_vel', dst='/jetrover/hardware/cmd_vel'),
                SetRemap(src='/cmd_vel', dst='/jetrover/hardware/unused_app_cmd_vel'),
                driver,
            ])
        actions.append(driver)
    return LaunchDescription(actions)
