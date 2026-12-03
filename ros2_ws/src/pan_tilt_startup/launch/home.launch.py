"""Start existing hardware bringup and then its asynchronous homing coordinator.

This includes pan_tilt_bringup/hardware.launch.py without overriding any of its
servo IDs, directions, or serial settings. Keep those in the existing launch file.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware_launch = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'launch', 'hardware.launch.py'
    ])
    startup_config = PathJoinSubstitution([
        FindPackageShare('pan_tilt_startup'), 'config', 'startup.yaml'
    ])
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(hardware_launch)),
        Node(
            package='pan_tilt_startup',
            executable='coordinator',
            name='pan_tilt_startup',
            parameters=[startup_config],
            output='screen',
        ),
    ])
