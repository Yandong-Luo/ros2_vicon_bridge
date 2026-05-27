from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('vicon_bridge')
    default_params = os.path.join(pkg, 'config', 'vicon_bridge.yaml')

    params_arg = DeclareLaunchArgument(
        'params', default_value=default_params,
        description='Path to the vicon_bridge parameter file')

    return LaunchDescription([
        params_arg,
        Node(
            package='vicon_bridge',
            executable='vicon_bridge_node',
            name='vicon_bridge',
            parameters=[LaunchConfiguration('params')],
            output='screen',
        ),
    ])
