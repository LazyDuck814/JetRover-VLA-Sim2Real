import ast, unittest
from pathlib import Path
from types import SimpleNamespace as NS
p = Path(__file__).resolve().parents[1] / 'scripts/frontier_bridge.py'
tree = ast.parse(p.read_text())
cls = next(x for x in tree.body if isinstance(x, ast.ClassDef))
methods = [x for x in cls.body if isinstance(
    x, ast.FunctionDef) and x.name in ('local_cb', 'retry_local')]
ns = {}
exec(compile(ast.fix_missing_locations(ast.Module(body=[ast.ClassDef(name='Bridge', bases=[
], keywords=[], body=methods, decorator_list=[])], type_ignores=[])), str(p), 'exec'), ns)


class RetryTests(unittest.TestCase):
    def test_keeps_pending_until_transform_arrives(self):
        b = ns['Bridge']()
        b.pending_local = []
        ready = False
        seen = []
        def project(msg): seen.append(msg); return ready
        b.project_local = project
        msg = NS(stamp=123)
        b.local_cb(msg)
        self.assertEqual(b.pending_local, [msg])
        ready = True
        b.retry_local()
        self.assertEqual(b.pending_local, [])
        self.assertIs(seen[0], seen[1])
