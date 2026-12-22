"""Common mission launch; topic/frame configuration is supplied by environment."""
from datetime import datetime, timezone
from pathlib import Path
import importlib.util
import uuid
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def setup(context):
    package = 'jetrover_bringup'
    lib = Path(get_package_prefix(package)) / 'lib' / package
    spec = importlib.util.spec_from_file_location(
        'jetrover_bringup_config', lib / 'bringup_config.py')
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    selected = LaunchConfiguration('environment').perform(context)
    custom = LaunchConfiguration('config').perform(context)
    if selected not in ('isaac', 'real'):
        raise ValueError('environment must be isaac or real')
    config_path = Path(custom) if custom else Path(
        get_package_share_directory(package)) / 'config' / f'{selected}.yaml'
    config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    if config.get('environment') != selected:
        raise ValueError('Launch environment and configuration disagree')
    for key in ('gpu', 'checkpoint', 'port', 'server_host'):
        value = LaunchConfiguration(key).perform(context)
        if value:
            config[key] = value
    detector_imgsz = LaunchConfiguration('detector_imgsz').perform(context)
    if detector_imgsz:
        if not detector_imgsz.isdecimal() or int(detector_imgsz) <= 0:
            raise ValueError('detector_imgsz must be a positive integer')
        config['detector_imgsz'] = int(detector_imgsz)
    objects = LaunchConfiguration('objects').perform(context)
    if objects:
        config.setdefault('collection', {}).update(enabled=True, objects=objects)

    def boolean(name):
        v = LaunchConfiguration(name).perform(context).lower()
        if v not in ('true', 'false'):
            raise ValueError(name + ' must be true or false')
        return v == 'true'
    execute = boolean('execute')
    if LaunchConfiguration('start_model_server').perform(context):
        config['start_model_server'] = boolean('start_model_server')
    packages = ('jetrover_navigation', 'jetrover_vision', 'jetrover_manipulation')
    shares = {p: Path(get_package_share_directory(p)) for p in (*packages, package)}
    prefixes = {p: Path(get_package_prefix(p)) for p in packages}
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '_' + uuid.uuid4().hex[:6]
    folder = Path(config['output_root']).expanduser() / ('trial_' + stamp)
    c = helper.prepare(config, shares, prefixes, folder)
    t = c['topics']
    paths = c['paths']
    sim = str(c['use_sim_time']).lower()

    def include(package, name, args):
        return GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(shares[package] / 'launch' / name)),
            launch_arguments={k: str(v) for k, v in args.items()}.items())])
    nav_config = yaml.safe_load(Path(paths['nav2']).read_text(encoding='utf-8'))
    remaps = []
    if c['use_sim_time'] and t['clock'] != '/clock':
        remaps.append(SetRemap(src='/clock', dst=t['clock']))
    detector_model = c.get('detector_model_path') or shares['jetrover_vision'] / 'weights/best.pt'
    actions = [LogInfo(msg=f'Mission logs: {folder} | environment={c["environment"]} | execute={execute}'),
               LogInfo(msg='[NAV CONFIG] planner=' + nav_config['planner_server']['ros__parameters']['GridBased']
                       ['plugin'] + ' | controller=' + nav_config['controller_server']['ros__parameters']['FollowPath']['plugin']),
               *remaps,
               include('jetrover_navigation', 'navigation.launch.py', dict(
                   use_sim_time=sim, nav2_params=paths['nav2'], slam_params=paths['slam'],
                   cmd_vel_topic=t['nav_velocity'], start_scan_filter=str(c['filter_scan']).lower(),
                   scan_raw_topic=t['scan_raw'], scan_topic=t['scan'], scan_filter_params=paths['scan_filter'])),
               include('jetrover_navigation', 'exploration.launch.py', dict(
                   start_navigation='false', auto_start='false', upstream_params=paths['frontier'],
                   use_sim_time=sim, base_frame=c['frames']['base'], map_frame=c['frames']['map'],
                   initial_spin=str(c['initial_spin']).lower())),
               include('jetrover_vision', 'approach.launch.py', dict(
                   execute='false', start_detector='true', vision_python=c['vision_python'],
                   detector_params=paths['detector'], model_path=Path(detector_model).expanduser(),
                   device=c['detector_device'], use_sim_time=sim,
                   status_topic=t['target_status'])),
               Node(package=package, executable='runtime_diagnostics', output='screen', prefix=[c['ros_python']],
                    parameters=[dict(cmd_vel_topic=t['cmd_vel'], odom_topic=t['odom'], source_topic=t['velocity_source'],
                                     nav_velocity_topic=t['nav_velocity'], approach_velocity_topic=t['approach_velocity'],
                                     arm_command_topic=t['arm_commands'], use_sim_time=c['use_sim_time'],
                                     base_frame=c['frames']['base'], evidence_path=str(folder / 'navigation_evidence.json'))]),
               Node(package=package, executable='velocity_gate', output='screen', prefix=[c['ros_python']],
                    parameters=[dict(output_topic=t['cmd_vel'], navigation_topic=t['nav_velocity'],
                                     approach_topic=t['approach_velocity'], source_topic=t['velocity_source'], timeout=c['velocity_timeout'],
                                     use_sim_time=c['use_sim_time'])])]
    if c['environment'] == 'real':
        if c.get('collection', {}).get('enabled') and 'bin_drop' not in c['commands']:
            actions.append(LogInfo(msg='[REAL] No collection.drop_config: bin alignment only, no release.'))
        actions.append(Node(package='jetrover_manipulation', executable='real_arm_adapter',
                            prefix=[c['ros_python']], output='screen', arguments=['--config', paths['servo_adapter']]))
    if c['start_model_server']:
        actions.append(include('jetrover_manipulation', 'grasp.launch.py', dict(
            config=paths['manipulation'], run_client='false', start_server='true')))
    rviz_value = LaunchConfiguration('rviz').perform(context)
    show_rviz = boolean('rviz') if rviz_value else c['environment'] == 'real'
    if show_rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='jetrover_rviz',
                            output='log', arguments=['-d', str(Path(get_package_share_directory(package)) / 'config/real.rviz')],
                            parameters=[{'use_sim_time': c['use_sim_time']}]))
    arguments = ['--config', paths['mission']] + (['--execute'] if execute else [])
    actions.append(Node(package=package, executable='mission_manager', output='screen', prefix=[c['ros_python']],
                        arguments=arguments, parameters=[{'use_sim_time': c['use_sim_time']}]))
    return actions


def generate_launch_description():
    defaults = {'config': '', 'execute': 'false',
                'environment': 'isaac',
                'gpu': '', 'checkpoint': '', 'port': '', 'server_host': '', 'start_model_server': '',
                'rviz': '', 'objects': '', 'detector_imgsz': ''}
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
                              OpaqueFunction(function=setup)])
