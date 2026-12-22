import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from costmap_projection import project_grid


class ProjectionTests(unittest.TestCase):
    def test_identity_preserves_cells(self):
        d, w, h, o = project_grid([0, 99, -1, 100], 2, 2, .1, (0., 0., 0.), (0., 0., 0.))
        self.assertEqual((w, h, o), (2, 2, (0., 0.)))
        self.assertEqual(d, [0, 99, -1, 100])

    def test_odom_translation(self):
        d, w, h, o = project_grid([100, 0], 2, 1, 1., (0., 0., 0.), (3., -2., 0.))
        self.assertEqual(o, (3., -2.))
        self.assertEqual(d, [100, 0])

    def test_rotation_preserves_obstacle(self):
        d, w, h, o = project_grid([100, 0], 2, 1, 1., (0., 0., 0.), (0., 0., math.pi / 2))
        self.assertEqual((w, h), (1, 2))
        self.assertEqual(o, (-1., 0.))
        self.assertEqual(d, [100, 0])

    def test_rotated_obstacle_not_lost(self):
        d, w, h, o = project_grid([100], 1, 1, 1., (0., 0., 0.), (0., 0., math.pi / 4))
        self.assertIn(100, d)
        self.assertGreaterEqual(d.count(100), 2)

    def test_invalid_geometry_rejected(self):
        with self.assertRaises(ValueError):
            project_grid([], 2, 2, 1., (0., 0., 0.), (0., 0., 0.))


if __name__ == '__main__':
    unittest.main()
