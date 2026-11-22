"""Launch YOLO_object_detection (wraps its CLI; no ROS topics, no arm motion).

    ros2 launch ~/visual_component/launch/YOLO_object_detection.launch.py
    ros2 launch ~/visual_component/launch/YOLO_object_detection.launch.py mode:=replay
"""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _params import GLOBAL_FILE, ROOT, YamlDefault, default_output, root_path, switch  # noqa: E402

PACKAGE = 'YOLO_object_detection'
ARGUMENTS = {
    'mode': 'live or replay',
    'python': 'System Python interpreter (workspace default)',
    'model': 'Segmentation checkpoint',
    'output': 'New output directory; empty creates a unique directory under output_root',
    'conf': 'Confidence threshold',
    'imgsz': 'Inference image size',
    'device': 'PyTorch inference device',
    'width': 'Camera width (workspace default)',
    'height': 'Camera height (workspace default)',
    'fps': 'Requested capture FPS, not inference throughput (workspace default)',
    'frames': 'Number of live frames; 0 means continuous saving (workspace default)',
    'preview': 'Display live overlay; false for headless operation (workspace default)',
    'serial': 'Optional RealSense serial number (workspace default)',
    'rgb': 'Replay color image',
    'depth': 'Replay native depth image',
    'calibration': 'Replay calibration',
}


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    mode = value('mode')
    if mode not in ('live', 'replay'):
        raise ValueError('mode must be live or replay')
    output = str(root_path(value('output'))) if value('output') else str(default_output(context, PACKAGE))
    command = [value('python'), '-m', PACKAGE, mode,
               '--model', str(root_path(value('model'))), '--output', output]
    for name in ('conf', 'imgsz', 'device'):
        command.extend(['--' + name, value(name)])
    if mode == 'live':
        for name in ('width', 'height', 'fps', 'frames'):
            command.extend(['--' + name, value(name)])
        if value('serial'):
            command.extend(['--serial', value('serial')])
        if switch('preview', value('preview')):
            command.append('--preview')
    else:
        for name in ('rgb', 'depth', 'calibration'):
            command.extend(['--' + name, str(root_path(value(name)))])
    return [ExecuteProcess(cmd=command, cwd=str(ROOT), output='screen',
                           additional_env={'PYTHONUNBUFFERED': '1'})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(ROOT / PACKAGE / 'config' / 'params.yaml'),
                              description='Package YAML; overrides the workspace YAML'),
        DeclareLaunchArgument('global_params_file', default_value=str(GLOBAL_FILE),
                              description='Workspace YAML shared by all packages'),
        *[DeclareLaunchArgument(name, default_value=YamlDefault(PACKAGE, name, ARGUMENTS), description=text)
          for name, text in ARGUMENTS.items()],
        OpaqueFunction(function=start),
    ])
