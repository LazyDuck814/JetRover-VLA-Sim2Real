import ast, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]


class DeploymentTests(unittest.TestCase):
    def test_scripts_have_linux_shebang(self):
        for p in (ROOT / 'scripts').glob('*.py'):
            self.assertNotIn(b'\r', p.read_bytes().split(b'\n')[0], str(p))

    def test_nodes_do_not_assign_reserved_handle(self):
        filename = 'frontier_bridge.py'
        tree = ast.parse((ROOT / 'scripts' / filename).read_text())
        for n in ast.walk(tree):
            if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store):
                self.assertNotEqual(n.attr, 'handle', filename)
