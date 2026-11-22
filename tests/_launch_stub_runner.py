"""Run a workspace launch file's start() against a minimal stand-in for ROS `launch`.

Usage: python _launch_stub_runner.py <launch name> [name=value ...]
Prints the subprocess command as JSON, or 'ValueError: ...' with exit code 3.
Used by test_launch_stubbed.py so launch logic is exercised even without ROS.
"""
import importlib.util
import json
from pathlib import Path
import sys
import types

ROOT = Path(__file__).resolve().parents[1]


class Substitution:
    def __init__(self, *args, **kwargs):
        pass


class LaunchConfiguration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        value = context[self.name]
        return value.perform(context) if hasattr(value, 'perform') else value


class DeclareLaunchArgument:
    def __init__(self, name, default_value=None, description=''):
        self.name, self.default_value = name, default_value


class ExecuteProcess:
    def __init__(self, cmd, cwd, output, additional_env):
        self.cmd, self.cwd, self.env = cmd, cwd, additional_env


launch = types.ModuleType('launch')
launch.Substitution = Substitution
launch.LaunchDescription = lambda entities: types.SimpleNamespace(entities=entities)
actions = types.ModuleType('launch.actions')
actions.DeclareLaunchArgument, actions.ExecuteProcess = DeclareLaunchArgument, ExecuteProcess
actions.OpaqueFunction = lambda function: function
substitutions = types.ModuleType('launch.substitutions')
substitutions.LaunchConfiguration = LaunchConfiguration
sys.modules.update({'launch': launch, 'launch.actions': actions, 'launch.substitutions': substitutions})

name, overrides = sys.argv[1], dict(arg.split('=', 1) for arg in sys.argv[2:])
spec = importlib.util.spec_from_file_location(name + '_stubbed', ROOT / 'launch' / f'{name}.launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
context = {e.name: e.default_value for e in module.generate_launch_description().entities
           if isinstance(e, DeclareLaunchArgument)}
context.update(overrides)
try:
    process = module.start(context)[0]
except ValueError as error:
    print(f'ValueError: {error}')
    sys.exit(3)
print(json.dumps(dict(cmd=process.cmd, env=process.env)))
