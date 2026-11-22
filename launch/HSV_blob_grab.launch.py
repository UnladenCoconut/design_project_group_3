"""Launch HSV_blob_grab (wraps its CLI; no ROS topics, no arm motion).

    ros2 launch ~/visual_component/launch/HSV_blob_grab.launch.py
    ros2 launch ~/visual_component/launch/HSV_blob_grab.launch.py depth:=true frames:=0
"""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _params import GLOBAL_FILE, ROOT, YamlDefault, as_list, default_output, root_path, switch  # noqa: E402

PACKAGE = 'HSV_blob_grab'
ARGUMENTS = {
    'mode': 'live or replay',
    'python': 'System Python interpreter (workspace default)',
    'colors': 'Targets list, e.g. [red, green_cylinder]; [all] = all seven targets',
    'square_fill_ratio': 'Blob/rectangle fill separating square (cuboid) from round (cylinder)',
    'hsv_config': 'HSV threshold YAML (package config)',
    'roi': 'Optional full-image bounds: "x0 y0 x1 y1"; empty means whole image',
    'min_aspect_ratio': 'Minimum stable long/short ratio, greater than 1',
    'width': 'Live camera width (workspace default)',
    'height': 'Live camera height (workspace default)',
    'fps': 'Requested camera FPS (workspace default)',
    'frames': 'Live frame limit; 0 continuously saves frames (workspace default)',
    'preview': 'Live overlay window; replay writes files without a blocking window (workspace default)',
    'serial': 'Optional RealSense serial (workspace default)',
    'rgb': 'Original replay colour image',
    'output': 'New output directory; empty creates a unique runs directory',
    'depth': 'Enable camera-frame candidate pose, never arm control',
    'depth_image': 'Single-image native uint16 depth PNG',
    'calibration': 'Single-image recorded_strings calibration JSON',
    'recording': 'SDK db3 replay; nonempty selects sequence instead of rgb',
    'start_frame': 'First recorded RGB index',
    'replay_frames': 'Recorded frame limit; 0 means all remaining',
    'video': 'Write lossy recording preview AVI',
    'min_quality': 'Deterministic geometric quality threshold, NOT probability',
    'overlap_iou': 'Oriented rectangle overlap gate; 0 suppresses every positive intersection',
    'confirm_frames': 'Independent consecutive observations before stable candidate',
    'smoothing_window': 'Bounded median window, at least confirm_frames',
    'max_gap_s': 'Maximum source-frame gap before confirmation resets',
    'association_px': 'Same-colour track displacement gate in pixels',
    'max_jump_m': 'Reject metric pose jumps beyond this distance',
    'max_angle_deg': 'Reject axis/normal jumps beyond this angle',
}


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def project_path(name):
        return str(root_path(value(name)))

    mode = value('mode')
    if mode not in ('live', 'replay'):
        raise ValueError('mode must be live or replay')
    preview = 'true' if switch('preview', value('preview')) else 'false'
    output = project_path('output') if value('output') else str(default_output(context, PACKAGE))
    command = [value('python'), '-m', PACKAGE,
               '--colors', *as_list('colors', value('colors')), '--hsv-config', project_path('hsv_config'),
               '--min-aspect-ratio', value('min_aspect_ratio'),
               '--square-fill-ratio', value('square_fill_ratio'), '--output', output]
    for name in ('depth','video'):
        if switch(name, value(name)): command.append('--'+name)
    for name in ('min_quality','overlap_iou','confirm_frames','smoothing_window','max_gap_s',
                 'association_px','max_jump_m','max_angle_deg'):
        command.extend(['--'+name.replace('_','-'),value(name)])
    roi = value('roi').split()
    if roi:
        if len(roi) != 4:
            raise ValueError('roi must contain four integers: x0 y0 x1 y1')
        try:
            bounds = [int(part) for part in roi]
        except ValueError as error:
            raise ValueError('roi must contain four integers') from error
        if not (0 <= bounds[0] < bounds[2] and 0 <= bounds[1] < bounds[3]):
            raise ValueError('roi must have nonnegative increasing bounds')
        command.extend(['--roi', *map(str, bounds)])
    if mode == 'live':
        command.append('--live')
        for name in ('width', 'height', 'fps', 'frames'):
            command.extend(['--'+name, value(name)])
        if value('serial'):
            command.extend(['--serial', value('serial')])
        command.append('--preview' if preview in ('true', '1') else '--no-preview')
    else:
        if value('recording'):
            command.extend(['--recording',project_path('recording'),'--start-frame',value('start_frame'),
                            '--replay-frames',value('replay_frames'),'--no-preview'])
        else:
            command.extend(['--rgb', project_path('rgb'), '--no-preview'])
            for name in ('depth_image','calibration'):
                if value(name): command.extend(['--'+name.replace('_','-'),project_path(name)])
    return [ExecuteProcess(cmd=command, cwd=str(ROOT), output='screen',
                           additional_env={'PYTHONUNBUFFERED': '1','OPENBLAS_NUM_THREADS':'1'})]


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
