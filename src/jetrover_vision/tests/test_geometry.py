import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from geometry import register_depth, rigid_transform, sample_target, sample_aligned_depth

K = [1, 0, 0, 0, 1, 0, 0, 0, 1]


class RegistrationTests(unittest.TestCase):
    def test_auto_roi_reads_the_already_aligned_pixel_grid(self):
        k = [100, 0, 32, 0, 100, 32, 0, 0, 1]
        shifted_k = [100, 0, 80, 0, 100, 32, 0, 0, 1]
        depth = np.zeros((64, 64))
        depth[38:40, 28:33] = .35
        depth[40:, :] = .9  # Floor immediately below the box must not vote.
        point, count = sample_aligned_depth(depth, [24, 24, 40, 40],
                                            k, [.1, 0, 0, 0, 0], 'plumb_bob', shifted_k, [], '', 0, 5, 10,
                                            use_grasp_roi=True)
        self.assertAlmostEqual(point[2], .35)
        self.assertEqual(count, 10)

    def test_aligned_depth_maps_distorted_color_pixel_to_rectified_depth(self):
        k = [100, 0, 100, 0, 100, 100, 0, 0, 1]
        depth = np.zeros((200, 200))
        depth[100, 150] = 1.2
        # x=0.5 with k1=0.4 projects to u=155 in RGB and u=150 in Depth.
        point, count = sample_aligned_depth(depth, [154, 99, 156, 101],
                                            k, [.4, 0, 0, 0, 0], 'plumb_bob', k, [], '', .2, 2.5, 1)
        np.testing.assert_allclose(point, [.6, 0, 1.2], atol=1e-4)
        self.assertEqual(count, 1)

    def test_aligned_depth_rejects_missing_range_data(self):
        with self.assertRaisesRegex(ValueError, 'Not enough valid aligned depth'):
            sample_aligned_depth(np.zeros((8, 8)), [0, 0, 8, 8],
                                 K, [], '', K, [], '', .2, 2.5, 3)

    def test_identity_preserves_depth_and_invalids(self):
        depth = np.array([[1., np.nan], [-1., 2.]])
        registered = register_depth(depth, K, K, np.eye(4), (2, 2), .2, 2.5)
        np.testing.assert_allclose(registered, [[1, np.inf], [np.inf, 2]])

    def test_different_intrinsics_and_resolution(self):
        registered = register_depth(np.ones((2, 2)), K,
                                    [2, 0, 0, 0, 2, 0, 0, 0, 1], np.eye(4), (4, 4), .2, 3)
        self.assertEqual(registered[2, 2], 1)
        self.assertTrue(np.isinf(registered[1, 1]))

    def test_translation_and_nearest_surface(self):
        transform = rigid_transform([1, 0, 0], [0, 0, 0, 1])
        registered = register_depth(np.array([[1., 2.]]), K, K, transform, (1, 3), .2, 3)
        self.assertEqual(registered[0, 1], 1)
        # Compress projection so two depth pixels hit one RGB pixel.
        registered = register_depth(np.array([[2., 1.]]), K,
                                    [.1, 0, 0, 0, 1, 0, 0, 0, 1], np.eye(4), (1, 1), .2, 3)
        self.assertEqual(registered[0, 0], 1)

    def test_behind_camera_is_rejected(self):
        transform = rigid_transform([0, 0, -2], [0, 0, 0, 1])
        registered = register_depth(np.ones((1, 1)), K, K, transform, (1, 1), .2, 3)
        self.assertTrue(np.isinf(registered).all())

    def test_depth_limits_and_box_exclude_background(self):
        registered = np.full((8, 8), 10.)
        registered[2:6, 2:6] = 1.
        point, count = sample_target(registered, [0, 0, 8, 8], K)
        self.assertEqual(count, 16)
        self.assertEqual(point[2], 1)
        clipped = register_depth(np.array([[0., .1, 1., 4.]]), K, K, np.eye(4), (1, 4), .2, 2.5)
        self.assertEqual(np.isfinite(clipped).sum(), 1)

    def test_empty_roi_and_bad_intrinsics(self):
        with self.assertRaises(ValueError):
            sample_target(np.full((4, 4), np.inf), [0, 0, 4, 4], K)
        with self.assertRaises(ValueError):
            register_depth(np.ones((1, 1)), [0] * 9, K, np.eye(4), (1, 1), .2, 3)

    def test_quaternion_rotation(self):
        transform = rigid_transform([0, 0, 0], [0, 0, 1, 1])
        np.testing.assert_allclose(transform[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
