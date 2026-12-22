import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from runtime_diagnostics import MotionWindow, grid_patch
from types import SimpleNamespace


class MotionTests(unittest.TestCase):
    def test_grid_evidence_preserves_origin_unknown_cells_and_center(self):
        v = lambda **kw: SimpleNamespace(**kw)
        grid = v(header=v(frame_id='map', stamp=v(sec=3, nanosec=0)),
                 info=v(origin=v(position=v(x=-1., y=-1., z=0.), orientation=v(x=0., y=0., z=0., w=1.)),
                        resolution=.1, width=20, height=20), data=[-1] * 400)
        grid.data[10 * 20 + 10] = 0
        result = grid_patch(grid, (.05, .05, 0.))
        self.assertEqual(result['center_cost'], 0)
        self.assertEqual(result['origin'][:2], [-1., -1.])
        self.assertIn(-1, result['patch']['data'])
        self.assertEqual(len(result['patch']['data']), result['patch']
                         ['width'] * result['patch']['height'])

    def window(self, command, moving=False):
        w = MotionWindow()
        result = None
        for i in range(61):
            value = w.update(i * .1, (i * .01 if moving else 0., 0., 0.), command)
            if value:
                result = value
        return result

    def test_stationary_with_linear_or_rotation_command_is_reported(self):
        self.assertIsNotNone(self.window((.2, 0.)))
        self.assertIsNotNone(self.window((0., 1.5)))

    def test_zero_command_or_actual_motion_is_not_reported(self):
        self.assertIsNone(self.window((0., 0.)))
        self.assertIsNone(self.window((.2, 0.), moving=True))

    def test_intermittent_turn_without_odom_progress_is_reported(self):
        window = MotionWindow()
        for i in range(51):
            command = (0., .35 if i <= 10 else 0.)
            result = window.update(i / 10, (0., 0., .0009 * i / 50), command)
        self.assertAlmostEqual(result['commanded_rotation_rad'], .35)
        self.assertAlmostEqual(result['odom_rotation_rad'], .0009)

    def test_clock_reset_discards_old_window(self):
        w = MotionWindow()
        w.update(10., (0, 0, 0), (.2, 0))
        self.assertIsNone(w.update(1., (0, 0, 0), (.2, 0)))
        self.assertIsNone(w.update(1.1, (0, 0, 0), (.2, 0)))
