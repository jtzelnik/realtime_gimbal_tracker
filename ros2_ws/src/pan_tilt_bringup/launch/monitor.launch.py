"""Watch and drive the robot from another machine: RViz + the slider GUI, nothing else.

    ros2 launch pan_tilt_bringup monitor.launch.py

For the laptop while the robot runs headless on the Orin:
    Orin:   ros2 launch pan_tilt_bringup all.launch.py show_rviz:=false sliders:=false
    laptop: ros2 launch pan_tilt_bringup monitor.launch.py   (after the Orin says READY)
Both containers use the host network and ROS_DOMAIN_ID=0, so they see each other's topics.
Don't start home/all/oak on the laptop at the same time: that would be a second robot stack
fighting over the same topics.

Uses rviz/monitor.rviz from pan_tilt_description: same as pan_tilt.rviz but the images come
over the network compressed (/compressed for RGB, /compressedDepth for depth) and with
Best Effort delivery, so a slow link drops old frames instead of falling behind.

Arguments: rviz (default true), sliders (default true), rviz_config (path to another layout).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_layout = PathJoinSubstitution([
        FindPackageShare('pan_tilt_description'), 'rviz', 'monitor.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sliders', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=default_layout),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config')], output='screen'),
        Node(package='pan_tilt_tools', executable='sliders',
             condition=IfCondition(LaunchConfiguration('sliders')), output='screen'),
    ])
