import ast
import sys
import unittest, yaml
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1] / 'config'
sys.path.insert(0, str(ROOT.parent / 'scripts'))
from recovery_clearance import reverse_clear


class RecoveryTests(unittest.TestCase):
    def test_only_used_navigator_loads_no_backup_tree(self):
        c = yaml.safe_load((ROOT / 'nav2_isaac.yaml').read_text(encoding='utf-8'))
        bt = c['bt_navigator']['ros__parameters']
        self.assertEqual(bt['navigators'], ['navigate_to_pose'])
        self.assertNotIn('navigate_through_poses', bt)
        launch = (ROOT.parent / 'launch/navigation.launch.py').read_text(encoding='utf-8')
        tree=ast.parse(launch)
        assignments=[value for node in ast.walk(tree) if isinstance(node,ast.Dict)
                     for key,value in zip(node.keys,node.values)
                     if isinstance(key,ast.Constant) and key.value=='default_nav_to_pose_bt_xml']
        self.assertEqual(len(assignments),1)
        self.assertEqual(ast.dump(assignments[0]),ast.dump(ast.parse("LaunchConfiguration('bt_xml')",mode='eval').body))

    def test_failed_frontier_is_suppressed_on_first_failure(self):
        c = yaml.safe_load((ROOT / 'frontier_ros2_isaac.yaml').read_text(encoding='utf-8')
                           )['frontier_explorer']['ros__parameters']
        self.assertTrue(c['frontier_suppression_enabled'])
        self.assertEqual(c['frontier_suppression_attempt_threshold'], 1)
        self.assertEqual(c['frontier_suppression_no_progress_timeout_s'], 60.)
        self.assertTrue(c['goal_skip_on_blocked_goal'])

    def test_global_soft_clearance_and_speed_limits(self):
        c = yaml.safe_load((ROOT / 'nav2_isaac.yaml').read_text(encoding='utf-8'))
        g = c['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(g['inflation_layer']['inflation_radius'], .45)
        self.assertEqual(g['inflation_layer']['cost_scaling_factor'], 5.)
        self.assertEqual(c['controller_server']['ros__parameters']
                         ['progress_checker']['movement_time_allowance'], 15.)
        f = c['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(f['desired_linear_vel'], .45)
        frontier = yaml.safe_load((ROOT / 'frontier_ros2_isaac.yaml').read_text(encoding='utf-8'))
        speed = frontier['frontier_bridge']['ros__parameters']['exploration_speed_mps']
        self.assertEqual(c['velocity_smoother']['ros__parameters']['max_velocity'][0], speed)
        self.assertEqual(frontier['frontier_explorer']['ros__parameters']['max_linear_speed_vmax'], speed)
        params = frontier['frontier_explorer']['ros__parameters']
        self.assertFalse(params['post_goal_settle_enabled'])
        self.assertEqual(params['post_goal_min_settle'], 0.)
        self.assertEqual(params['map_processing_rate_hz'], 5.)
        self.assertEqual(speed, .60)
        smoother = c['velocity_smoother']['ros__parameters']
        self.assertEqual(f['rotate_to_heading_angular_vel'], 2.2)
        self.assertEqual(frontier['frontier_explorer']['ros__parameters']['max_angular_speed_wmax'], 2.2)
        self.assertEqual((smoother['max_velocity'][2], smoother['min_velocity'][2]), (2.2, -2.2))
        self.assertEqual((smoother['max_accel'][2], smoother['max_decel'][2]), (6., -6.))

    def test_recovery_tree_is_bounded_and_has_no_forced_spin(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(ROOT / 'exploration_nav.xml').getroot()
        self.assertEqual(root.find('.//RecoveryNode').attrib['number_of_retries'], '2')
        self.assertEqual(len(root.findall('.//BackUp')), 0)
        self.assertEqual(len(root.findall('.//Spin')), 0)
        self.assertEqual(len(root.findall('.//Wait')), 0)
        for n in root.findall('.//RecoveryNode'):
            self.assertEqual(len(list(n)), 2)

    def test_isaac_retreat_runs_after_tracking_failure_and_forces_a_new_plan(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(ROOT / 'exploration_nav_isaac.xml').getroot()
        self.assertEqual(root.find('include').get('path'), 'exploration_nav.xml')
        recovery = root.find('.//RecoveryNode')
        self.assertEqual(recovery.get('number_of_retries'), '1')
        self.assertEqual(recovery[0].get('ID'), 'MainTree')
        conditions, backup, replan = recovery[1]
        self.assertEqual(conditions.tag, 'Fallback')
        planner, check = conditions
        self.assertEqual(planner.tag, 'AreErrorCodesPresent')
        self.assertEqual(planner.get('error_code'), '{compute_path_error_code}')
        self.assertEqual(planner.get('error_codes_to_check'), '205')
        self.assertEqual(check.tag, 'WouldAControllerRecoveryHelp')
        self.assertEqual(check.get('error_code'), '{follow_path_error_code}')
        self.assertEqual(backup.get('server_name'), 'collision_retreat')
        self.assertEqual(backup.get('backup_speed'), '0.08')
        self.assertEqual(replan.tag, 'ComputePathToPose')

    def test_retreat_separates_front_overlap_but_requires_a_clear_sweep(self):
        def clear(obstacles):
            data = [0] * 400
            for column, row, cost in obstacles:
                data[row * 20 + column] = cost
            grid = data, 20, 20, .05, -.505, -.505
            return reverse_clear(grid, (0., 0., 0.), (-.24, .32, -.19, .19), .15, .03)

        self.assertTrue(clear([(16, 12, 100)]))  # Existing front overlap clears during retreat.
        self.assertFalse(clear([(12, 12, 100)]))  # Front overlap still present at the end.
        self.assertFalse(clear([(5, 12, 100)]))  # Existing rear overlap.
        self.assertFalse(clear([(3, 12, 100)]))  # New obstacle in the swept area.
        self.assertFalse(clear([(2, 12, 100)]))  # Obstacle within braking margin.
        self.assertFalse(clear([(3, 12, -1)]))  # Unknown rear cell.

    def test_progress_counts_actual_rotation(self):
        c = yaml.safe_load((ROOT / 'nav2_isaac.yaml').read_text(encoding='utf-8'))
        p = c['controller_server']['ros__parameters']['progress_checker']
        self.assertEqual(p['plugin'], 'nav2_controller::PoseProgressChecker')
        self.assertGreater(p['required_movement_angle'], 0)

    def test_planning_failure_does_not_trigger_reverse_recovery(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(ROOT / 'exploration_nav.xml').getroot()
        for name, check, action in [('PlanningRecovery', 'WouldAPlannerRecoveryHelp', 'ComputePathToPose'),
                                    ('TrackingRecovery', 'WouldAControllerRecoveryHelp', 'FollowPath')]:
            recovery = root.find(f'.//RecoveryNode[@name="{name}"]')
            self.assertEqual(recovery[0].tag, action)
            self.assertEqual(recovery[1][0].tag, check)
            self.assertEqual(recovery[1][1].tag, 'ClearEntireCostmap')
        self.assertEqual(len(root.findall('.//BackUp')), 0)

    def test_valid_path_is_kept_but_tracking_failure_explicitly_replans(self):
        import xml.etree.ElementTree as ET
        root = ET.parse(ROOT / 'exploration_nav.xml').getroot()
        reuse = root.find('.//ReactiveSequence[@name="KeepPathForUnchangedGoal"]')
        self.assertEqual(reuse[0].tag, 'Inverter')
        self.assertEqual(reuse[0][0].tag, 'GlobalUpdatedGoal')
        self.assertEqual(reuse[1].tag, 'IsPathValid')
        outer = root.find('.//RecoveryNode[@name="NavigateRecovery"]')
        self.assertEqual(outer[0].tag, 'PipelineSequence')
        self.assertIsNotNone(outer[0].find(
            './RateController/Fallback/RecoveryNode/ComputePathToPose'))
        recovery = outer[1]
        self.assertEqual(recovery.attrib['name'], 'ClearAndReplan')
        self.assertEqual([x.attrib['service_name'] for x in recovery.findall('./ClearEntireCostmap')],
                         ['local_costmap/clear_entirely_local_costmap', 'global_costmap/clear_entirely_global_costmap'])
        self.assertEqual(recovery[-1].tag, 'ComputePathToPose')
        self.assertEqual(recovery[-1].get('path'), '{path}')
        self.assertEqual(root.find('.//FollowPath').get('progress_checker_id'), 'progress_checker')
