"""ROS 없이 실행하는 배포 전 연결 검사. 실제 주행 검증은 아님."""
import ast
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def main():
    root = Path(__file__).resolve().parents[1]
    for path in root.rglob('*.py'):
        ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    package = ET.parse(root / 'package.xml').getroot()
    assert package.findtext('name') == 'jetrover_navigation'
    cfg = yaml.safe_load((root / 'config/nav2_isaac.yaml').read_text(encoding='utf-8'))
    assert not {'amcl', 'map_server'} & cfg.keys()
    for name in ('controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother'):
        assert cfg[name]['ros__parameters']['use_sim_time'] is True
    for name in ('local_costmap', 'global_costmap'):
        c = cfg[name][name]['ros__parameters']
        assert c['robot_base_frame'] == 'base_link'
        assert all(x in c for x in c['plugins'])
        assert c['obstacle_layer']['scan']['topic'] == '/scan'
    c = cfg['controller_server']['ros__parameters']
    assert c['progress_checker_plugins'] == ['progress_checker']
    v = cfg['velocity_smoother']['ros__parameters']
    frontier = yaml.safe_load((root / 'config' / 'frontier_ros2_isaac.yaml').read_text(encoding='utf-8'))
    speed = frontier['frontier_bridge']['ros__parameters']['exploration_speed_mps']
    assert c['FollowPath']['desired_linear_vel'] <= speed == v['max_velocity'][0]
    assert c['FollowPath']['rotate_to_heading_angular_vel'] == v['max_velocity'][2]
    assert c['FollowPath']['allow_reversing'] is False
    assert c['FollowPath']['use_collision_detection'] is True
    planner = cfg['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'] == 'nav2_smac_planner::SmacPlannerLattice'
    assert planner['allow_reverse_expansion'] is False
    assert v['scale_velocities'] is True
    tree = ET.parse(root / 'config/exploration_nav.xml')
    assert tree.find('.//BackUp') is None
    assert tree.find('.//RateController/Fallback/RecoveryNode/ComputePathToPose') is not None
    assert tree.find('.//IsPathValid') is not None
    recovery = tree.find('.//RecoveryNode[@name="NavigateRecovery"]')
    assert recovery is not None and len(list(recovery)) == 2
    assert recovery[0].tag == 'PipelineSequence'
    assert recovery[1].attrib.get('name') == 'ClearAndReplan'
    assert recovery[1][-1].tag == 'ComputePathToPose'
    launch = (root / 'launch/navigation.launch.py').read_text(encoding='utf-8')
    assert launch.count("('cmd_vel', '/navigation/cmd_vel_raw')") == 3
    assert "('cmd_vel_smoothed', LaunchConfiguration('cmd_vel_topic'))" in launch
    for folder in ('launch', 'config', 'scripts'):
        for path in (root / folder).rglob('*'):
            if path.is_file() and path.suffix in ('.py', '.yaml'):
                text = path.read_text(encoding='utf-8')
                assert '/home/ubuntu' not in text, path
                assert "get_package_share_directory('navigation')" not in text, path
                assert "get_package_share_directory('jetrover_slam')" not in text, path
    for path in (root / 'config').glob('*.yaml'):
        yaml.safe_load(path.read_text(encoding='utf-8'))
    print('[PASS] Python/YAML/XML, local dependencies, Jazzy keys and velocity routing')
    print('[NOT TESTED] ROS build, lifecycle, sensors, navigation and physical motion')


if __name__ == '__main__':
    main()
