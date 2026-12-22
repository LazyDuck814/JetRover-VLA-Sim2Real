"""Own server + one grasp/check trial. No base motion, detector or automatic reset."""
from pathlib import Path
import importlib.util
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def setup(context):
    path = LaunchConfiguration('config').perform(context)
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    for key in ('checkpoint', 'gpu', 'port', 'server_host', 'policy_python', 'ros_python',
                'seconds', 'chunk_steps', 'seed', 'output', 'prompt'):
        value = LaunchConfiguration(key).perform(context)
        if value != '':
            config[key] = value

    def flag(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ('true', 'false'):
            raise ValueError(f'{name} must be true or false')
        return value == 'true'
    execute, start_server, run_client = flag('execute'), flag('start_server'), flag('run_client')
    for key in ('async_inference', 'smolvla_compile', 'smolvla_tf32', 'smolvla_decoder_bf16'):
        if LaunchConfiguration(key).perform(context):
            config[key] = flag(key)
    if not start_server and not run_client:
        raise ValueError('Both server and client disabled')
    lib = Path(get_package_prefix('jetrover_manipulation')) / 'lib/jetrover_manipulation'
    spec = importlib.util.spec_from_file_location(
        'jetrover_manipulation_runtime', lib / 'package_runtime.py')
    runtime = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runtime)
    server_cmd, client_cmd = runtime.commands(config, lib, execute)
    server = ExecuteProcess(cmd=server_cmd, output='screen',
                            additional_env={'PYTHONUNBUFFERED': '1', 'PYTHONPATH': ''})
    client = ExecuteProcess(cmd=client_cmd, output='screen',
                            additional_env={'PYTHONUNBUFFERED': '1'})
    actions = [LogInfo(msg=f'Model: {config["checkpoint"]} | execute={execute} | no base commands')]
    if run_client:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=client,
                                                          on_exit=[EmitEvent(event=Shutdown(reason='Grasp/check client exited; see its exit code and trial log'))])))
    if start_server:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=server,
                                                          on_exit=[EmitEvent(event=Shutdown(reason='Owned policy server exited'))])))
        if run_client:
            gate = runtime.ReadyGate()

            def ready(event):
                return [client] if gate.feed(event.text) else []
            actions.append(RegisterEventHandler(OnProcessIO(target_action=server, on_stdout=ready)))
        actions.append(server)
    else:
        actions.append(client)
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('jetrover_manipulation'))
    defaults = {'config': str(share / 'config/isaac.yaml'), 'execute': 'false',
                'start_server': 'true', 'run_client': 'true'}
    defaults.update({key: '' for key in ('checkpoint', 'gpu', 'port', 'server_host',
                                         'policy_python', 'ros_python', 'seconds', 'chunk_steps', 'seed', 'output', 'prompt',
                                         'async_inference', 'smolvla_compile', 'smolvla_tf32', 'smolvla_decoder_bf16')})
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
                              OpaqueFunction(function=setup)])
