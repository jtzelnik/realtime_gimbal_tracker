"""Slider GUI for moving yaw/pitch by hand.

    ros2 launch pan_tilt_bringup sliders.launch.py

Needs the motors running (home.launch.py) and should be started after homing says READY
(all.launch.py does that automatically). Sends nothing until you press Move or enable
Live control. Details: pan_tilt_tools/README.md.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='pan_tilt_tools', executable='sliders', output='screen'),
    ])
