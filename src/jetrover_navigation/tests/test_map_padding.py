import importlib.util, unittest, math
from pathlib import Path
from types import SimpleNamespace as NS
p = Path(__file__).resolve().parents[1] / 'scripts/map_padding.py'
spec = importlib.util.spec_from_file_location('padding', p)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class PaddingTests(unittest.TestCase):
    def message(self, yaw=0):
        return NS(info=NS(width=2, height=2, resolution=.1, origin=NS(position=NS(x=.08, y=-.1), orientation=NS(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))), data=[0, 100, -1, 42])

    def test_preserves_cells_and_only_adds_unknown(self):
        source = self.message()
        out = m.padded_map(source, .6)
        n = 6
        w = 14
        self.assertEqual(out.info.width, w)
        self.assertEqual(out.info.height, w)
        for y in range(14):
            for x in range(14):
                self.assertEqual(out.data[y * w + x], source.data[(y - n)
                                 * 2 + x - n] if n <= y < n + 2 and n <= x < n + 2 else -1)
        self.assertAlmostEqual(out.info.origin.position.x, -.52)
        self.assertEqual(source.info.width, 2)

    def test_rotated_origin_is_shifted_in_grid_axes(self):
        out = m.padded_map(self.message(math.pi / 2), .1)
        self.assertAlmostEqual(out.info.origin.position.x, .18)
        self.assertAlmostEqual(out.info.origin.position.y, -.2)

    def test_rejects_bad_dimensions(self):
        msg = self.message()
        msg.data = []
        with self.assertRaises(ValueError):
            m.padded_map(msg, .6)
