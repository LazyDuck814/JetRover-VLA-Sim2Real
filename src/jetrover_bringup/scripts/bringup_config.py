"""Environment-specific topic/frame wiring. Writes run-local config copies only."""
from copy import deepcopy
from pathlib import Path
import os
import runpy
import math
import xml.etree.ElementTree as ET
import yaml


def parse_collection_objects(value):
    parts = value.split(',') if isinstance(value, str) else value
    labels = [part.strip().lower() for part in parts] if isinstance(parts, list) and all(
        isinstance(part, str) for part in parts) else []
    allowed = {'blacklego', 'blueblock', 'greenblock', 'redblock', 'whitelego', 'yellowlego'}
    unique = set(labels)
    if not labels or len(unique) != len(labels) or not unique.issubset(allowed):
        raise ValueError(f'objects requires 1 to {len(allowed)} distinct labels from {sorted(allowed)}')
    return labels


def validate(config):
    if config['environment'] not in ('isaac', 'real'):
        raise ValueError('Unknown environment')
    for key in ('ros_python', 'vision_python', 'policy_python', 'checkpoint'):
        if not config.get(key):
            raise ValueError('Missing environment setting: ' + key)
    for group in ('topics', 'frames'):
        for key, value in config[group].items():
            if not isinstance(value, str) or not value:
                raise ValueError(f'Unconfirmed {group}.{key}')
    t = config['topics']
    if len({t['cmd_vel'], t['nav_velocity'], t['approach_velocity']}) != 3:
        raise ValueError('Final/nav/approach velocity topics must be separate')
    if not config['grasp'].get('ros_joint_names') or len(set(config['grasp']['ros_joint_names'])) != 6:
        raise ValueError('Six ROS joint names in model order are required')
    if bool(config['use_sim_time']) != (config['environment'] == 'isaac'):
        raise ValueError('Isaac uses simulation time; real robot uses system time')
    travel = config.get('travel_pose')
    if travel is not None:
        key = 'wrist_pulse' if config['environment'] == 'real' else 'wrist_rad'
        value = travel.get(key) if isinstance(travel, dict) else None
        valid = (type(value) is int and 0 <= value <= 1000 if key == 'wrist_pulse'
                 else type(value) in (int, float) and 0 < value < math.pi / 2)
        if not valid or 'wrist_goal' not in config['approach']:
            raise ValueError(f'Travel pose requires a valid {key} and an approach wrist goal')
    if 'motion' in config:
        for key in ('linear_speed', 'angular_speed', 'smoother_linear_speed',
                    'linear_accel', 'angular_accel', 'linear_decel', 'angular_decel',
                    'behavior_max_rotational_vel', 'behavior_min_rotational_vel', 'behavior_rotational_acc_lim'):
            value = config['motion'][key]
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError('Invalid motion limit: ' + key)
    collection = config.get('collection', {})
    if collection.get('objects'):
        parse_collection_objects(collection['objects'])
        if not collection.get('enabled'):
            raise ValueError('Requested objects require the collection mission')
    if collection.get('enabled'):
        for key in ('object_standoff', 'bin_standoff', 'bin_distance'):
            value = collection.get(key)
            minimum = .25 if key == 'bin_distance' else .30
            if type(value) not in (int, float) or not minimum <= value <= 2.:
                raise ValueError('Invalid collection distance: ' + key)
        if collection['bin_standoff'] <= collection['bin_distance']:
            raise ValueError('Bin navigation standoff must exceed the final approach distance')


def rewrite(value, config, key=''):
    if isinstance(value, dict):
        return {k: rewrite(v, config, k) for k, v in value.items()}
    if isinstance(value, list):
        return [rewrite(v, config, key) for v in value]
    t, f = config['topics'], config['frames']
    if key == 'use_sim_time':
        return config['use_sim_time']
    if key == 'odom_topic':
        return t['odom']
    mapping = {'base_link': f['base'], 'odom': f['odom'], 'map': f['map'],
               'lidar_frame': f['lidar'], '/scan_raw': t['scan_raw'], '/scan': t['scan'], '/odom': t['odom']}
    return mapping.get(value, value) if isinstance(value, str) else value


def humble_nav_plugins(data):
    """Use pluginlib names exported by the installed Humble packages."""
    from ament_index_python.packages import get_package_share_directory

    aliases = {}
    for package in ('nav2_smac_planner', 'nav2_behaviors', 'nav2_smoother'):
        share = Path(get_package_share_directory(package))
        for path in share.rglob('*.xml'):
            for entry in ET.parse(path).getroot().iter('class'):
                implementation = entry.get('type')
                if implementation:
                    exported_name = entry.get('name') or implementation
                    aliases[implementation] = exported_name
                    # Humble exports DriveOnHeading<> under a non-template name.
                    aliases[implementation.split('<', 1)[0]] = exported_name

    def convert(value):
        if isinstance(value, dict):
            return {key: aliases.get(item, item) if key == 'plugin' and isinstance(item, str)
                    else convert(item) for key, item in value.items()}
        if isinstance(value, list):
            return [convert(item) for item in value]
        return value

    data = convert(data)
    controller = data['controller_server']['ros__parameters']
    checkers = controller.pop('progress_checker_plugins', ['progress_checker'])
    if len(checkers) != 1:
        raise ValueError('Humble requires one progress checker')
    controller['progress_checker_plugin'] = checkers[0]
    return data


def apply_motion_profile(data, config, kind):
    """Apply the physical robot's limits to all navigation speed consumers."""
    if config['environment'] != 'real' or 'motion' not in config:
        return data
    limits = config['motion']
    linear, angular = limits['linear_speed'], limits['angular_speed']
    if kind == 'nav2':
        controller = data['controller_server']['ros__parameters']['FollowPath']
        controller.update(desired_linear_vel=linear, rotate_to_heading_angular_vel=angular,
                          approach_velocity_scaling_dist=.5, max_angular_accel=limits['angular_accel'], min_approach_linear_velocity=min(
                              0.015, linear),
                          regulated_linear_scaling_min_speed=min(0.03, linear))
        smoother = data['velocity_smoother']['ros__parameters']
        smoother.update(max_velocity=[limits['smoother_linear_speed'], 0.0, angular], min_velocity=[0.0, 0.0, -angular],
                        max_accel=[limits['linear_accel'], 0.0, limits['angular_accel']],
                        max_decel=[-limits['linear_decel'], 0.0, -limits['angular_decel']])
        behaviors = data['behavior_server']['ros__parameters']
        behaviors.update(max_rotational_vel=limits['behavior_max_rotational_vel'],
                         min_rotational_vel=limits['behavior_min_rotational_vel'],
                         rotational_acc_lim=limits['behavior_rotational_acc_lim'])
    elif kind == 'frontier':
        data['frontier_explorer']['ros__parameters'].update(
            max_linear_speed_vmax=linear, max_angular_speed_wmax=angular,
            post_goal_settle_enabled=True, post_goal_min_settle=1., map_processing_rate_hz=1.)
        data['frontier_bridge']['ros__parameters']['exploration_speed_mps'] = 0.
    return data


def prepare(config, shares, prefixes, folder):
    config = deepcopy(config)
    validate(config)
    if config.get('collection', {}).get('objects'):
        labels = parse_collection_objects(config['collection']['objects'])
        config['collection']['objects'] = labels
        config['target_class'] = labels[0]
    folder = Path(folder)
    output = folder / 'config'
    output.mkdir(parents=True, exist_ok=False)

    def load(package, name):
        return yaml.safe_load((Path(shares[package]) / 'config' / name).read_text(encoding='utf-8'))

    paths = {}

    def write_config(name, data):
        path = output / f'{name}.yaml'
        path.write_text(yaml.safe_dump(data), encoding='utf-8')
        paths[name] = str(path)
        return path

    for name, source in [('nav2', 'nav2_isaac.yaml'), ('slam', 'isaac_slam.yaml'),
                         ('scan_filter', 'lidar_filters.yaml'), ('frontier', 'frontier_ros2_isaac.yaml')]:
        data = rewrite(load('jetrover_navigation', source), config)
        data = apply_motion_profile(data, config, name)
        if name == 'nav2' and os.environ.get('ROS_DISTRO') == 'humble':
            data = humble_nav_plugins(data)
        write_config(name, data)
    t = config['topics']
    detector = load('jetrover_vision', 'yolo26_isaac.yaml')
    detector_params = detector['jetrover_detector']['ros__parameters']
    detector_params.update(config.get('detector_depth', {}))
    detector_params['map_frame'] = config['frames']['map']
    detector_params['trashbox_class'] = config.get('trashbox_class', 'trashbox')
    detector_params['trashbox_map_path'] = str(folder / 'trashbox_map.json')
    detector_params['pause_after_approach'] = config.get('detector_pause_after_approach', False)
    collection = config.get('collection', {})
    detector_params['map_collectibles'] = collection.get('enabled', False)
    if detector_params['map_collectibles']:
        if config['environment'] == 'isaac':
            detector_params['map_require_full_box'] = True
        detector_params['pause_after_approach'] = False
        if collection.get('objects'):
            detector_params['collection_classes'] = collection['objects']
    if config['environment'] == 'real':
        detector_params['depth_failure_path'] = str(folder / 'depth_failure.npz')
    detector_params.update(
        confidence=config.get('detector_confidence', detector_params.get('confidence', 0.30)),
        imgsz=config.get('detector_imgsz', detector_params['imgsz']),
        max_inference_hz=config.get('detector_max_inference_hz',
                                    detector_params['max_inference_hz']),
        use_sim_time=config['use_sim_time'], rgb_topic=t['rgb'], depth_topic=t['depth'],
        color_info_topic=t['color_info'], depth_info_topic=t['depth_info'],
        base_frame=config['frames']['base'], target_class=config['target_class'], device=config['detector_device'])
    write_config('detector', detector)
    lib = Path(prefixes['jetrover_manipulation']) / 'lib/jetrover_manipulation'
    runtime_path = lib / 'package_runtime.py'
    if not runtime_path.is_file():
        runtime_path = Path(shares['jetrover_manipulation']) / 'scripts/package_runtime.py'
    runtime = runpy.run_path(str(runtime_path))
    grasp_command = runtime['grasp_command']
    real = config['environment'] == 'real'
    if real:
        share = Path(shares.get('jetrover_bringup', Path(__file__).resolve().parents[1]))
        defaults = yaml.safe_load((share / 'config/real.yaml').read_text(encoding='utf-8'))
        manipulation = dict(defaults['grasp'], model_joint_names=runtime['MODEL_JOINTS'])
        placement = defaults['placement']
    else:
        manipulation = load('jetrover_manipulation', 'isaac.yaml')
        placement = load('jetrover_manipulation', 'placement.yaml')
    manipulation.update({k: config[k] for k in ('checkpoint', 'gpu', 'port', 'server_host',
                                                'policy_python', 'ros_python')})
    manipulation.update(config['grasp'])
    manipulation['environment'] = config['environment']
    manipulation.update(image_topic=t['rgb'], joint_topic=t['joint_states'], clock_topic=t['clock'],
                        command_topic=t['arm_commands'], output=str(folder / 'grasp'))
    config['policy_profile'] = {
        key: manipulation[key] for key in ('smolvla_compile', 'inference_steps') if key in manipulation
    }
    if manipulation.get('smolvla_tf32'):
        config['policy_profile']['float32_matmul_precision'] = 'high'
    if manipulation.get('smolvla_decoder_bf16'):
        config['policy_profile']['smolvla_decoder_dtype'] = 'bfloat16'
    write_config('manipulation', manipulation)
    approach_executable = str(Path(prefixes['jetrover_vision']) / 'lib/jetrover_vision/align_target')
    status_topic = '/vision/collection_target' if collection.get('enabled') else t['target_status']

    def approach_command(settings):
        args = [config['ros_python'], '-u', approach_executable]
        for key, value in settings.items():
            args += ['--' + key.replace('_', '-'), str(value)]
        if 'wrist_goal' in settings:
            args += ['--joint-state-topic', t['joint_states'], '--arm-command-topic', t['arm_commands']]
        return args + ['--base-frame', config['frames']['base'], '--status-topic', status_topic,
                       '--cmd-vel-topic', t['approach_velocity'], '--use-sim-time', str(config['use_sim_time']).lower()]

    config['commands'] = {'approach': approach_command(config['approach']),
                          'grasp': grasp_command(manipulation, lib, execute=True)}
    placement.update(config.get('placement', {}))
    placement.update(environment=config['environment'], ros_joint_names=config['grasp']['ros_joint_names'],
                     joint_topic=t['joint_states'], command_topic=t['arm_commands'], clock_topic=t['clock'])
    placement_path = write_config('placement', placement)
    place_executable = str(Path(prefixes['jetrover_manipulation']) / 'lib/jetrover_manipulation/place_client')

    def place_command(kind, settings_path, *flags):
        return [config['ros_python'], '-u', place_executable, '--config', str(settings_path),
                '--execute', *flags, '--output', str(folder / f'{kind}.jsonl')]

    config['commands']['carry'] = place_command('carry', placement_path, '--carry-only')
    if collection.get('enabled'):
        bin_approach = {key: value for key, value in config['approach'].items() if not key.startswith('wrist_')}
        bin_approach.update(collection.get('bin_approach', {}))
        bin_limit = .42 if config['environment'] == 'isaac' else .04
        bin_approach.update(distance=collection['bin_distance'], forward_speed=min(bin_approach['forward_speed'], bin_limit),
                            require_live_depth='true')
        if bin_approach['distance_reference'] == 'base':
            bin_approach['target_x'] = collection['bin_distance']
        config['commands']['bin_approach'] = approach_command(bin_approach)
        if collection.get('drop_config'):
            source = collection['drop_config']
            prefix = 'package://jetrover_manipulation/config/'
            if source.startswith(prefix):
                drop_settings = load('jetrover_manipulation', source[len(prefix):])
            else:
                drop_settings = yaml.safe_load(Path(source).expanduser().read_text(encoding='utf-8'))
            measured_drop = real and 'inset_m' in drop_settings
            if measured_drop and (bin_approach['distance_reference'] != 'base' or not bin_approach.get('base_tolerance')):
                raise ValueError('Hardware bin placement requires measured base alignment')
            if (drop_settings.get('environment') != config['environment'] or
                    drop_settings.get('distance_reference', 'camera') != bin_approach['distance_reference'] or
                    drop_settings.get('bin_distance') != collection['bin_distance']
                    or (not measured_drop and 'return_knots_rad' not in drop_settings)):
                raise ValueError('Bin drop calibration must match the environment and final alignment distance')
            drop_settings.update(ros_joint_names=placement['ros_joint_names'], joint_topic=t['joint_states'],
                                 command_topic=t['arm_commands'], clock_topic=t['clock'])
            config['bin_uses_front_x'] = not real or measured_drop
            path = write_config('bin_drop', drop_settings)
            config['commands']['bin_drop'] = place_command('bin_drop', path, '--bin-drop')
    if config['environment'] == 'real':
        servo = load('jetrover_manipulation', 'servo_real.yaml')
        servo.update(command_topic=t['arm_commands'],
                     state_topic=t['joint_states'], clock_topic=t['clock'])
        servo.update(config.get('servo_adapter', {}))
        write_config('servo_adapter', servo)
    travel = config.get('travel_pose')
    if travel is not None:
        command = [config['ros_python'], '-u', str(Path(prefixes['jetrover_manipulation']) /
                                                   'lib/jetrover_manipulation/travel_pose')]
        if config['environment'] == 'real':
            command += ['--command-topic', servo['servo_topic'], '--wrist-pulse', str(travel['wrist_pulse'])]
            grip_hold = ['--gripper-pulse', str(servo['gripper']['closed_pulse'])]
        else:
            command += ['--command-topic', t['arm_commands'], '--wrist-rad', str(travel['wrist_rad']),
                        '--joint-state-topic', t['joint_states'], '--clock-topic', t['clock']]
            grip_hold = ['--gripper-rad', '0.5']
        config['commands'].update(approach_pose=command, carry_pose=command + grip_hold)
    config['run_dir'] = str(folder)
    paths['mission'] = str(output / 'mission.yaml')
    config['paths'] = dict(paths)
    Path(paths['mission']).write_text(yaml.safe_dump(config), encoding='utf-8')
    return config
