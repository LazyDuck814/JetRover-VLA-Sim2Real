"""Package integration checks without importing ROS, CUDA or torch locally."""
import ast
from copy import deepcopy
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch, Mock
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'scripts' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def function(path, name):
    return next(n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
                if isinstance(n, ast.FunctionDef) and n.name == name)


class PackageTests(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((ROOT / 'config/isaac.yaml').read_text(encoding='utf-8'))
        self.runtime = load('package_runtime')

    def test_launch_commands_and_check_default(self):
        server, client = self.runtime.commands(self.config, '/package/lib')
        self.assertNotIn('--execute', client)
        self.assertIn('--execute', self.runtime.commands(self.config, '/package/lib', True)[1])
        self.assertIn(str(Path('/package/lib/policy_server')), server)
        self.assertIn(str(Path('/package/lib/grasp_client')), client)
        self.assertIn('--hold-after-return', client)
        self.assertIn('--async', client)
        self.assertNotIn('--pregrasp-adjust', client)
        for flag in ('--smolvla-compile', '--smolvla-tf32'):
            self.assertIn(flag, server)
        self.assertNotIn('--smolvla-decoder-bf16', server)
        disabled = dict(self.config, hold_after_return=False)
        self.assertNotIn('--hold-after-return',
                         self.runtime.commands(disabled, '/package/lib', True)[1])
        self.assertIn('/020000/pretrained_model', self.config['checkpoint'])
        self.assertIn('/models/smolvla/', self.config['checkpoint'])
        self.assertEqual(self.config['chunk_steps'], 50)
        self.assertEqual(self.config['inference_steps'], 10)
        self.assertEqual(self.config['gripper_max'], 1.5)
        for cmd in (server, client):
            self.assertFalse(any('/tools/' in str(arg) for arg in cmd))

    def test_ready_is_buffered_and_one_shot(self):
        gate = self.runtime.ReadyGate()
        self.assertFalse(gate.feed(b'[WARMUP] dummy inference\n[REA'))
        self.assertTrue(gate.feed(b'DY] http://127.0.0.1:8096 | model\n'))
        self.assertFalse(gate.feed(b'[READY] http://127.0.0.1:8096'))

    def test_mapping_order_is_validated(self):
        config = deepcopy(self.config)
        config['model_joint_names'][0] = 'bad'
        with self.assertRaises(ValueError):
            self.runtime.commands(config, '/lib')
        config = deepcopy(self.config)
        config['ros_joint_names'][1] = config['ros_joint_names'][0]
        with self.assertRaises(ValueError):
            self.runtime.commands(config, '/lib')

    def test_wrong_checkpoint_is_rejected(self):
        info = dict(model='smolvla', checkpoint=self.config['checkpoint'],
                    joint_names=self.config['model_joint_names'], action_shape=[50, 6],
                    fps=30, action_semantics='absolute_joint_position_target_rad')
        self.runtime.validate_health(info, self.config['checkpoint'])
        with self.assertRaisesRegex(RuntimeError, 'Wrong checkpoint'):
            self.runtime.validate_health(info, '/wrong/pretrained_model')
        info['fps'] = 60
        with self.assertRaisesRegex(RuntimeError, 'Incompatible'):
            self.runtime.validate_health(info)

    def test_runtime_compiles_denoising_and_changes_only_language_decoder_dtype(self):
        from types import SimpleNamespace as NS
        decoder = Mock()
        model = NS(denoise_step=Mock(), vlm_with_expert=NS(get_vlm_model=lambda: NS(text_model=decoder)))
        torch = NS(cuda=NS(is_bf16_supported=lambda: True), bfloat16=object(),
                   compile=Mock(), get_float32_matmul_precision=lambda: 'high')
        args = NS(smolvla_decoder_bf16=True, smolvla_compile=True)
        original = model.denoise_step
        info = load('policy_server').configure_inference(NS(model=model), torch, args)
        decoder.to.assert_called_once_with(dtype=torch.bfloat16)
        torch.compile.assert_called_once_with(original)
        self.assertIs(model.denoise_step, torch.compile.return_value)
        self.assertEqual(info['smolvla_decoder_dtype'], 'bfloat16')

    def test_latest_inputs_allow_small_skew_but_wait_for_large_skew_and_stale_images(self):
        import threading, time
        from types import SimpleNamespace
        ns = {'np': np, 'time': time, 'JOINTS': ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint'],
              'ObservationPending': RuntimeError}
        exec(compile(ast.Module(body=[function(
            ROOT / 'scripts/grasp_client.py', '_snapshot')], type_ignores=[]), '<snapshot>', 'exec'), ns)
        now = time.monotonic()
        node = SimpleNamespace(environment='isaac', lock=threading.Lock(), reset=False, rgb=np.zeros((2, 2, 3)),
                               clock_ns=10_000_000_000, image_ns=9_400_000_000, clock_wall=now, image_wall=now,
                               joint_stamps={j: 10_000_000_000 for j in ns['JOINTS']},
                               received={j: now for j in ns['JOINTS']}, positions={j: 0. for j in ns['JOINTS']})
        rgb, q, stamp = ns['_snapshot'](node)
        self.assertEqual(stamp, 10_000_000_000)
        self.assertEqual(len(q), 6)
        node.image_ns = 9_000_000_000
        ns['_snapshot'](node)
        node.environment = 'real'
        ns['_snapshot'](node)
        node.image_ns = 8_700_000_000
        with self.assertRaisesRegex(RuntimeError, '1.25'):
            ns['_snapshot'](node)
        node.image_ns = 9_400_000_000
        node.image_wall = now - 3
        with self.assertRaises(RuntimeError):
            ns['_snapshot'](node)

    def test_image_transport_isaac_unchanged_real_resizes(self):
        from PIL import Image as PILImage
        import threading, time
        from types import SimpleNamespace
        ns = {'np': np, 'PILImage': PILImage, 'time': time}
        tree = function(ROOT / 'scripts/grasp_client.py', 'image')
        exec(compile(ast.Module(body=[tree], type_ignores=[]), '<image>', 'exec'), ns)
        for env, h, w in [('isaac', 360, 640), ('real', 480, 640)]:
            rgb = np.zeros((h, w, 3), dtype=np.uint8)
            rgb[:, :, 0] = 201
            msg = SimpleNamespace(encoding='rgb8', height=h, width=w, step=w * 3, data=rgb.tobytes(),
                                  header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)))
            node = SimpleNamespace(environment=env, lock=threading.Lock())
            ns['image'](node, msg)
            self.assertEqual(node.rgb.shape, (360, 640, 3))
            self.assertTrue(np.all(node.rgb[:, :, 0] == 201))
            self.assertEqual(node.image_ns, 1000000000)
            if env == 'isaac':
                np.testing.assert_array_equal(node.rgb, rgb)

    def test_rate_limits_and_dt_cap(self):
        path = ROOT / 'scripts/grasp_client.py'
        speeds = np.array([.5, 1.3, .9, .7, .7, 1.5])
        ns = {'np': np, 'MAX_TARGET_SPEED': speeds, 'GRIPPER_MAX': 1.25}
        exec(compile(ast.Module(body=[function(path, 'limit_target')],
             type_ignores=[]), str(path), 'exec'), ns)
        for dt in (.01, 1 / 30, .1):
            q = np.array([0., -.8, 2., 1.2, 0., 0.])
            target = np.array([3., -3., -3., 3., 3., 2.])
            expected = q + np.array([1, -1, -1, 1, 1, 1]) * speeds * min(dt, .05)
            np.testing.assert_allclose(ns['limit_target'](target, q, dt), expected)

    def test_ros_joint_name_mapping(self):
        class Message:
            def __init__(self): self.header = Mock()
        ns = {'JointState': Message, 'JOINTS': self.config['model_joint_names'], 'time': Mock()}
        nodes = [function(ROOT / 'scripts/grasp_client.py', name) for name in ('joints', 'command')]
        exec(compile(ast.Module(body=nodes, type_ignores=[]), '<mapping>', 'exec'), ns)
        node = Mock()
        node.lock = Mock(__enter__=Mock(), __exit__=Mock())
        node.ros_joint_names = ['arm_a', 'arm_b', 'arm_c', 'arm_d', 'arm_e', 'grip']
        node.model_names = dict(zip(node.ros_joint_names, self.config['model_joint_names']))
        node.positions, node.received, node.joint_stamps = {}, {}, {}
        msg = Mock(name=['grip'])
        msg.name = ['grip', 'wheel', 'arm_a']
        msg.position = [.45, 9., .1]
        msg.header.stamp.sec, msg.header.stamp.nanosec = 1, 2
        ns['joints'](node, msg)
        self.assertEqual(node.positions, {'r_joint': .45, 'joint1': .1})
        q = [.1, .2, .3, .4, .5, .45]
        ns['command'](node, q, 1000000002)
        sent = node.pub.publish.call_args.args[0]
        self.assertEqual(sent.name, node.ros_joint_names)
        self.assertEqual(sent.position, q)

    def test_package_name_and_python_syntax(self):
        self.assertEqual(ET.parse(ROOT / 'package.xml').getroot().findtext('name'),
                         'jetrover_manipulation')
        for path in ROOT.rglob('*.py'):
            ast.parse(path.read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
