"""Start the A2M12, existing filter and filtered RViz view."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_driver(context):
    # An omitted CLI port must preserve the serial_port saved in params_file.
    params = LaunchConfiguration('params_file').perform(context)
    port = LaunchConfiguration('serial_port').perform(context).strip()
    settings = [params]
    if port:
        settings.append({'serial_port': port})
    return [Node(
        package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
        parameters=settings, output='screen',
    )]


def generate_launch_description():
    share = Path(get_package_share_directory('lidar_filter_demo'))
    params = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='',
                              description='Explicit device path; empty inherits params_file'),
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/params.yaml')),
        OpaqueFunction(function=start_driver, condition=IfCondition(LaunchConfiguration('driver'))),
        Node(
            package='lidar_filter_demo', executable='filter_demo', name='lidar_filter_demo',
            parameters=[params], output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(share / 'rviz/demo.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen',
        ),
    ])
