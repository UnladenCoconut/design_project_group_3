"""Start the A2M12, existing filter and filtered RViz view."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('lidar_filter_demo'))
    params = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/params.yaml')),
        Node(
            package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
            parameters=[params, {'serial_port': ParameterValue(
                LaunchConfiguration('serial_port'), value_type=str)}],
            condition=IfCondition(LaunchConfiguration('driver')), output='screen',
        ),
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
