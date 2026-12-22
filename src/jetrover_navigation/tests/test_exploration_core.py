import json
import math
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from exploration_core import planar_pose, save_home


class ExplorationTests(unittest.TestCase):
    def test_home_matches_map_transform(self):
        transform = SimpleNamespace(translation=SimpleNamespace(x=1.25, y=-.3),
                                    rotation=SimpleNamespace(x=0., y=0., z=.5, w=math.sqrt(.75)))
        with TemporaryDirectory(dir=Path(__file__).parent) as folder:
            path = Path(folder) / 'navigation/home.json'
            save_home(path, 'map', planar_pose(transform), 7.5)
            home = json.loads(path.read_text())
        self.assertAlmostEqual(home.pop('yaw'), math.pi / 3)
        self.assertEqual(home, dict(frame='map', x=1.25, y=-.3, sim_time=7.5))
