import sys
from pathlib import Path
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mission_core import TargetWindow


def target(t, box=(150, 300, 180, 359)):
    return dict(width=640, height=360, box=box, stamp=dict(sec=0, nanosec=int(t * 1e9)))


class TargetWindowTests(unittest.TestCase):
    def test_top_edge_is_rejected_without_requiring_vertical_center(self):
        gate = TargetWindow(seconds=0, frames=1)
        self.assertFalse(gate.update(target(0, (200, 0, 230, 20)), True))
        self.assertTrue(gate.update(target(.1, (200, 300, 230, 360)), True))

    def test_edge_box_never_confirms(self):
        gate = TargetWindow()
        for t in (0, .1, .2, .3):
            self.assertFalse(gate.update(target(t, (10, 100, 40, 140)), True))

    def test_bottom_target_can_confirm(self):
        gate = TargetWindow()
        self.assertFalse(gate.update(target(0), True))
        self.assertFalse(gate.update(target(.1), True))
        self.assertTrue(gate.update(target(.2), True))

    def test_duplicates_loss_and_long_gaps(self):
        gate = TargetWindow()
        for _ in range(10):
            self.assertFalse(gate.update(target(0), True))
        self.assertFalse(gate.update(None, False))
        self.assertFalse(gate.update(target(.2), True))
        self.assertFalse(gate.update(target(.3), True))
        self.assertFalse(gate.update(target(1), True))
        self.assertFalse(gate.update(target(.1), True))

    def test_center_only_is_not_enough_if_box_clipped(self):
        gate = TargetWindow()
        for t in (0, .1, .2):
            self.assertFalse(gate.update(target(t, (80, 100, 300, 200)), True))
