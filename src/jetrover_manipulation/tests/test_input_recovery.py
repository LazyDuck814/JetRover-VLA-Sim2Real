import ast, io, json, base64
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import unittest, urllib.request, urllib.error, tempfile
import numpy as np
from PIL import Image as PILImage

ROOT = Path(__file__).resolve().parents[1]


class RecoveryTests(unittest.TestCase):
    def load(self, names):
        tree = ast.parse((ROOT / 'scripts/grasp_client.py').read_text(encoding='utf-8'))
        nodes = [n for n in tree.body if isinstance(
            n, (ast.ClassDef, ast.FunctionDef)) and n.name in names]
        for c in tree.body:
            if isinstance(c, ast.ClassDef) and c.name == 'Bridge':
                nodes.extend(n for n in c.body if isinstance(
                    n, ast.FunctionDef) and n.name in names)
        env = dict(np=np, io=io, json=json, base64=base64, PILImage=PILImage)
        exec(compile(ast.Module(body=nodes, type_ignores=[]), 'client', 'exec'), env)
        return env

    def test_input_wait_survives_timeout_and_records_paused_time(self):
        ns = self.load({'snapshot', 'ObservationPending'})
        clock = [0.]
        ns['time'] = NS(monotonic=lambda: clock[0],
                        sleep=lambda dt: clock.__setitem__(0, clock[0] + dt))
        for environment in ('real', 'isaac'):
            node = NS(sync_timeout=.05, recovery_id=0, paused_seconds=0., environment=environment)
            node._snapshot = Mock(side_effect=[ns['ObservationPending']('stale')] * 20 + [('rgb', 'q', 123)])
            self.assertEqual(ns['snapshot'](node), ('rgb', 'q', 123))
            self.assertEqual(node.recovery_id, 1)
            self.assertGreaterEqual(node.paused_seconds, .19)

    def test_policy_transport_recovery_discards_old_observation(self):
        ns = self.load({'predict', 'PolicyRecovered'})
        ns['time'] = NS(monotonic=lambda: 0., monotonic_ns=lambda: 1)
        reply = io.BytesIO(json.dumps(
            dict(prompt='pick', actions=np.zeros((50, 6)).tolist())).encode())
        opener = Mock(side_effect=[urllib.error.URLError('offline'), reply])
        ns['urllib'] = NS(request=NS(Request=urllib.request.Request,
                          urlopen=opener), error=urllib.error)
        args = NS(prompt='pick', seed=42, server_host='localhost',
                  port=8096, environment='real', stop_event=Mock())
        args.stop_event.wait.return_value = False
        with tempfile.TemporaryDirectory(dir=ROOT / 'tests') as d:
            self.assertTrue(Path(d).resolve().is_relative_to(ROOT.resolve()))
            with self.assertRaises(ns['PolicyRecovered']):
                ns['predict'](args, Path(d), 0, np.zeros((2, 2, 3), dtype=np.uint8), np.zeros(6))
        self.assertEqual(opener.call_count, 2)


if __name__ == '__main__':
    unittest.main()
