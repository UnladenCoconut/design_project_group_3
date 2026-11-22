"""Build the subprocess command of a workspace launch file without starting it."""
import importlib.util
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]
try:
    from launch import LaunchContext  # noqa: F401  (a bare launch/ folder is not ROS)
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


def launch_command(launch_name, package_yaml=None, global_yaml=None, **overrides):
    """Return (command list, environment dict). YAML arguments are file contents or None."""
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    path = ROOT / 'launch' / f'{launch_name}.launch.py'
    spec = importlib.util.spec_from_file_location(f'{launch_name}_launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with tempfile.TemporaryDirectory() as directory:
        configurations = {}
        if package_yaml is not None:
            configurations['params_file'] = str(Path(directory) / 'package.yaml')
            Path(configurations['params_file']).write_text(package_yaml, encoding='utf-8')
        if global_yaml is not None:
            configurations['global_params_file'] = str(Path(directory) / 'global.yaml')
            Path(configurations['global_params_file']).write_text(global_yaml, encoding='utf-8')
        context = LaunchContext()
        context.launch_configurations.update(configurations)
        context.launch_configurations.update(overrides)
        for entity in module.generate_launch_description().entities:
            if entity.__class__.__name__ == 'DeclareLaunchArgument':
                entity.execute(context)
        process = module.start(context)[0]
        environment = {perform_substitutions(context, k): perform_substitutions(context, v)
                       for k, v in process.additional_env}
        return [perform_substitutions(context, arg) for arg in process.cmd], environment
