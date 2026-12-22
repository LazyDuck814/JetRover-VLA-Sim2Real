import unittest, yaml
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]


class CollisionConfigTests(unittest.TestCase):
    def test_global_clearance_bias_preserves_local_margin(self):
        g = self.c['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(g['inflation_layer']['inflation_radius'], .45)
        self.assertEqual(g['inflation_layer']['cost_scaling_factor'], 5.)
        self.assertGreater(self.c['planner_server']['ros__parameters']
                           ['GridBased']['cost_penalty'], 2.)
        self.assertEqual(self.c['local_costmap']['local_costmap']
                         ['ros__parameters']['inflation_layer']['inflation_radius'], .2)

    def setUp(self): self.c = yaml.safe_load(
        (ROOT / 'config/nav2_isaac.yaml').read_text(encoding='utf-8'))

    def test_local_costmap_retains_previously_mapped_walls(self):
        c = self.c['local_costmap']['local_costmap']['ros__parameters']
        self.assertEqual(c['plugins'], ['static_layer', 'obstacle_layer', 'inflation_layer'])
        self.assertEqual(c['static_layer']['map_topic'], '/map')
        self.assertTrue(c['static_layer']['map_subscribe_transient_local'])
        self.assertTrue(c['static_layer']['subscribe_to_updates'])
        self.assertTrue(c['static_layer']['footprint_clearing_enabled'])
        self.assertTrue(c['rolling_window'])
        self.assertFalse(c['track_unknown_space'])
        self.assertTrue(self.c['global_costmap']['global_costmap']
                        ['ros__parameters']['track_unknown_space'])
        self.assertTrue(self.c['planner_server']['ros__parameters']['GridBased']['allow_unknown'])

    def test_navigation_uses_local_grid_and_robot_polygon(self):
        b = self.c['behavior_server']['ros__parameters']
        self.assertNotIn('backup', b['behavior_plugins'])
        self.assertEqual(b['local_costmap_topic'], 'local_costmap/costmap_raw')
        self.assertEqual(b['local_footprint_topic'], 'local_costmap/published_footprint')
        local = self.c['local_costmap']['local_costmap']['ros__parameters']
        glob = self.c['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(local['footprint'], glob['footprint'])

    def test_forward_planning_and_tracking_keep_collision_detection(self):
        planner = self.c['planner_server']['ros__parameters']['GridBased']
        follow = self.c['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(planner['plugin'], 'nav2_smac_planner::SmacPlannerLattice')
        self.assertFalse(planner['allow_reverse_expansion'])
        self.assertFalse(planner['analytic_expansion_max_cost_override'])
        self.assertTrue(planner['allow_unknown'])
        self.assertEqual(
            follow['plugin'], 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
        self.assertTrue(follow['use_collision_detection'])
        self.assertFalse(follow['allow_reversing'])
        self.assertTrue(follow['use_rotate_to_heading'])
        self.assertEqual(self.c['velocity_smoother']['ros__parameters']['min_velocity'][0], -0.08)
        self.assertTrue(self.c['velocity_smoother']['ros__parameters']['scale_velocities'])
        local = self.c['local_costmap']['local_costmap']['ros__parameters']
        self.assertEqual(follow['inflation_cost_scaling_factor'],
                         local['inflation_layer']['cost_scaling_factor'])
