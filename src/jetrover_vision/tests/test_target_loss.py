import ast, json, time, unittest
from pathlib import Path
from types import SimpleNamespace as NS
ROOT = Path(__file__).resolve().parents[1]


class LossTests(unittest.TestCase):
    def test_lost_target_does_not_reuse_last_turn_when_hold_disabled(self):
        tree = ast.parse((ROOT / 'scripts/approach_controller.py').read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        funcs = [n for n in cls.body if isinstance(
            n, ast.FunctionDef) and n.name == 'status_callback']
        ns = {'json': json, 'time': time}
        exec(compile(ast.Module(body=funcs, type_ignores=[]), '<loss>', 'exec'), ns)
        events = []
        node = NS(mission_state='APPROACH_TARGET', ACTIVE_STATES={'APPROACH_TARGET'}, last_direction='left',
                  now=lambda: 2., last_found_time=1., get_parameter=lambda k: NS(value=0.),
                  hold_or_align=lambda d: events.append('old_turn'), search=lambda: events.append('stop_search_disabled'))
        ns['status_callback'](node, NS(data=json.dumps({'found': False, 'depth_valid': False})))
        self.assertEqual(events, ['stop_search_disabled'])

    def test_rgb_without_depth_still_aligns_but_never_advances(self):
        tree=ast.parse((ROOT/'scripts/approach_controller.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        funcs=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='status_callback']
        ns={'json':json,'time':time}
        exec(compile(ast.Module(body=funcs,type_ignores=[]),'<align>','exec'),ns)
        params={'require_valid_depth':True,'align_without_depth':True,'depth_hold_sec':1.5}
        for direction in ('left','right','center'):
            events=[]
            node=NS(mission_state='APPROACH_TARGET',ACTIVE_STATES={'APPROACH_TARGET'},
                    now=lambda: 1.,last_direction='',last_depth_valid_time=0.,as_bool=bool,
                    get_parameter=lambda k:NS(value=params[k]),
                    hold_or_align=lambda d:events.append(d),search=lambda:events.append('search'))
            ns['status_callback'](node,NS(data=json.dumps(dict(found=True,depth_valid=False,direction=direction))))
            self.assertEqual(events,[direction])

    def test_real_base_frame_supported(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            'approach_status', ROOT / 'scripts/approach_status.py')
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        source = dict(found=True, stale=False, box=[310, 20, 330, 40], width=640, depth_valid=True,
                      target_xyz_camera=[0, 0, .3], base_valid=True, base_frame='base_footprint', target_xyz_base=[.25, 0, 0])
        self.assertTrue(mod.adapt_status(source, target_x=.25,
                        base_frame='base_footprint')['reached'])
        self.assertFalse(mod.adapt_status(source, target_x=.25)['reached'])
