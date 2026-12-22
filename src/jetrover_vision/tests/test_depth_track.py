import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from geometry import track_box


class DepthTrackTests(unittest.TestCase):
    def test_moving_partial_object_and_floor(self):
        depth = np.repeat(np.linspace(.65, .32, 360)[:, None], 640, axis=1)
        box = [307, 323, 337, 355]
        self.assertIsNone(track_box(depth, box, .31))
        depth[338:, 299:329] -= .025
        self.assertEqual(track_box(depth, box, .31), [299, 338, 329, 360])
        self.assertIsNone(track_box(depth, box, .445))

    def test_ambiguous_candidates_and_invalid_depth(self):
        depth = np.full((360, 640), .345)
        depth[320:340, 295:315] = depth[320:340, 325:345] = .31
        self.assertIsNone(track_box(depth, [310, 320, 330, 340], .31))
        depth[:] = np.nan
        self.assertIsNone(track_box(depth, [310, 320, 330, 340], .31))
