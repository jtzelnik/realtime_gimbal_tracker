"""Start the laser on/off driver (laser_driver) with this robot's settings (config/laser.yaml).

    ros2 launch pan_tilt_bringup laser.launch.py

Holds header pin 32 (GPIO line PG.06) low = laser off from the moment it starts.
  /laser/enable (std_msgs/Bool, in):  true turns it on, but only for 200 ms; keep sending
                                      true (e.g. every frame) to keep it on
  /laser/state  (std_msgs/Bool, out): what the pin is actually doing
Try it:  ros2 topic pub -r 20 /laser/enable std_msgs/msg/Bool "{data: true}"   (Ctrl+C = off)
Orin only (needs the GPIO pin); all.launch.py includes it. Circuit and safety notes:
ros2_ws/README.md, "Laser".
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'laser.yaml'])
    return LaunchDescription([
        Node(
            package='laser_driver',
            executable='laser_node',
            # node name = topic prefix (/laser/enable, /laser/state) and the key in laser.yaml
            name='laser',
            parameters=[params],
            output='screen',
        ),
    ])
