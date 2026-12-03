"""Start the TFmini Plus lidar driver with this robot's settings (config/tfmini.yaml).

    ros2 launch pan_tilt_bringup tfmini.launch.py
    ros2 launch pan_tilt_bringup tfmini.launch.py port:=/dev/ttyUSB0   # if on a USB adapter

Publishes sensor_msgs/Range on /tfmini/range (~100 Hz, metres) in frame tfmini_range_frame,
which comes from the URDF: run it next to home/view (or use all.launch.py, which includes
it) so RViz can place the reading on the robot.
Default port: /dev/ttyTHS1 = the Orin's 40-pin header UART (pins 8 TX / 10 RX, JetPack 6).
Wiring, checks and the meaning of inf/NaN readings: ros2_ws/README.md, "TFmini".
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'tfmini.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyTHS1',
                              description='serial port the TFmini is wired to'),
        Node(
            package='tfmini_driver',
            executable='tfmini_node',
            # node name = topic prefix (/tfmini/range) and the key in tfmini.yaml
            name='tfmini',
            # later entries override earlier ones: the launch argument beats the YAML
            parameters=[params, {'port': LaunchConfiguration('port')}],
            output='screen',
        ),
    ])
