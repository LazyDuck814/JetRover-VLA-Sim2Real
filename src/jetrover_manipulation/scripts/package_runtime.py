"""SmolVLA launch arguments and server readiness checks."""
import json
from pathlib import Path
import time
import urllib.request

MODEL_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint']


class ReadyGate:
    def __init__(self):
        self.buffer = ''
        self.started = False

    def feed(self, text):
        if isinstance(text, bytes):
            text = text.decode('utf-8', errors='replace')
        self.buffer = (self.buffer + text)[-8192:]
        if not self.started and '[READY] http://' in self.buffer:
            self.started = True
            return True
        return False


def commands(config, executable_dir, execute=False):
    client = grasp_command(config, executable_dir, execute)
    root = Path(executable_dir)
    server = [str(config['policy_python']), '-u', str(root / 'policy_server'),
              '--checkpoint', str(config['checkpoint']), '--gpu', str(config['gpu']),
              '--host', str(config['server_host']), '--port', str(config['port'])]
    if 'inference_steps' in config:
        server += ['--inference-steps', str(config['inference_steps'])]
    for key in ('smolvla_compile', 'smolvla_tf32', 'smolvla_decoder_bf16'):
        if config.get(key, False):
            server.append('--' + key.replace('_', '-'))
    return server, client


def grasp_command(config, executable_dir, execute=False):
    if config['model_joint_names'] != MODEL_JOINTS:
        raise ValueError('Model order must remain joint1..joint5,r_joint')
    joints = config['ros_joint_names']
    if len(joints) != 6 or len(set(joints)) != 6 or not all(isinstance(j, str) and j for j in joints):
        raise ValueError('Provide six unique ROS joint names in model order')
    client = [str(config['ros_python']), '-u', str(Path(executable_dir) / 'grasp_client')]
    for key in ('server_host', 'port', 'server_timeout', 'seconds', 'chunk_steps', 'seed',
                'sync_timeout', 'prompt', 'image_topic', 'joint_topic',
                'clock_topic', 'command_topic', 'gripper_max'):
        client += ['--' + key.replace('_', '-'), str(config[key])]
    client += ['--environment', config.get('environment', 'isaac')]
    if config.get('hold_after_return', False):
        client.append('--hold-after-return')
    if config.get('pregrasp_adjust', False):
        client.append('--pregrasp-adjust')
    if config.get('async_inference', False):
        client.append('--async')
    client += ['--expected-checkpoint', str(config['checkpoint']), '--joint-names', *joints]
    if execute:
        client.append('--execute')
    return client + ['--output', str(Path(config['output']).expanduser())]


def validate_health(info, checkpoint=None):
    if (info.get('model') != 'smolvla' or info.get('joint_names') != MODEL_JOINTS
            or info.get('action_shape') != [50, 6] or info.get('fps') != 30
            or info.get('action_semantics') != 'absolute_joint_position_target_rad'):
        raise RuntimeError(f'Incompatible policy server: {info}')
    if checkpoint and Path(info.get('checkpoint', '')).resolve() != Path(checkpoint).resolve():
        raise RuntimeError(f'Wrong checkpoint: server={info.get("checkpoint")}, expected={checkpoint}')
    return info


def wait_for_policy(host, port, timeout, checkpoint=None):
    deadline = time.monotonic() + timeout
    print(f'[SERVER WAIT] http://{host}:{port} | timeout={timeout:g}s', flush=True)
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('Policy server readiness timed out; no arm commands sent')
        try:
            with urllib.request.urlopen(f'http://{host}:{port}/health', timeout=min(2., remaining)) as response:
                info = json.load(response)
        except OSError:
            time.sleep(min(.2, max(0., deadline - time.monotonic())))
            continue
        return validate_health(info, checkpoint)
