"""Launch the HSV_blob_grab ROS 2 node (subscribes to the RealSense driver; publishes poses).

Start the camera first, in another terminal (shared with other nodes):
    ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
Then:
    ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py
    ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py colors:="[red, green_cylinder]"
"""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _params import GLOBAL_FILE, ROOT, YamlDefault, as_list, root_path, switch  # noqa: E402

SECTION = 'HSV_blob_grab_node'
ARGUMENTS = {
    'python': 'System Python interpreter (workspace default)',
    'node_name': 'ROS node name; topics are /<node_name>/...',
    'color_topic': 'Colour image topic from the camera driver',
    'depth_topic': 'Depth topic ALIGNED to colour',
    'camera_info_topic': 'CameraInfo of the aligned depth',
    'rate_hz': 'Processing/publishing rate; newest frame is used, older ones dropped',
    'sync_slop_s': 'Max time difference when pairing colour/depth/info',
    'depth_scale': 'Metres per raw depth unit (RealSense 16UC1: 0.001)',
    'publish_overlay': 'Publish the annotated image on ~/overlay',
    'colors': 'Targets list, e.g. [red, green_cylinder]; [all] = all seven targets',
    'roi': 'Optional "x0 y0 x1 y1"; empty = whole image',
    'hsv_config': 'HSV threshold YAML',
    'min_aspect_ratio': 'long/short >= this is a bar (180 deg symmetric)',
    'square_fill_ratio': 'fill >= this is square/cuboid (90 deg), else round/cylinder',
    'min_quality': 'Geometric quality gate [0,1]; NOT a probability',
    'overlap_iou': 'Oriented rectangle overlap suppression; 0 = no intersection allowed',
    'window_s': 'Stabilization window in seconds (5-10 s)',
    'min_samples': 'Valid poses needed inside the window before LOCKED',
    'min_span_ratio': 'Samples must span at least this fraction of the window',
    'max_gap_s': 'Track dropped / pose invalid after this long without a valid sample',
    'association_px': 'Same-colour tracking gate in pixels',
    'max_position_std_m': 'LOCKED only if position spread <= this',
    'max_angle_std_deg': 'LOCKED only if closing-axis spread <= this',
    'outlier_position_m': 'Samples farther than this from the median are outliers',
    'outlier_angle_deg': 'Samples whose axis differs more than this are outliers',
    'min_inlier_ratio': 'LOCKED only if at least this fraction are inliers',
}


def ros_value(name, text):
    if name == 'colors':
        return '[' + ', '.join(as_list(name, text)) + ']'
    if name == 'publish_overlay':
        return 'true' if switch(name, text) else 'false'
    if name == 'hsv_config':
        return str(root_path(text))
    return text if text != '' else "''"


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if float(value('rate_hz')) <= 0:
        raise ValueError('rate_hz must be positive')
    roi = value('roi').split()
    if roi and (len(roi) != 4 or not all(part.lstrip('-').isdigit() for part in roi)):
        raise ValueError('roi must be empty or four integers: x0 y0 x1 y1')
    command = [value('python'), '-m', 'HSV_blob_grab.node', '--ros-args', '-r', f"__node:={value('node_name')}"]
    for name in ARGUMENTS:
        if name in ('python', 'node_name'):
            continue
        command.extend(['-p', f'{name}:={ros_value(name, value(name))}'])
    return [ExecuteProcess(cmd=command, cwd=str(ROOT), output='screen',
                           additional_env={'PYTHONUNBUFFERED': '1', 'OPENBLAS_NUM_THREADS': '1'})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(ROOT / 'HSV_blob_grab' / 'config' / 'params.yaml'),
                              description='Package YAML (section HSV_blob_grab_node); overrides the workspace YAML'),
        DeclareLaunchArgument('global_params_file', default_value=str(GLOBAL_FILE),
                              description='Workspace YAML shared by all packages'),
        *[DeclareLaunchArgument(name, default_value=YamlDefault(SECTION, name, ARGUMENTS), description=text)
          for name, text in ARGUMENTS.items()],
        OpaqueFunction(function=start),
    ])
