"""Start the TFmini Plus lidar driver with this robot's settings (config/tfmini.yaml).

    ros2 launch pan_tilt_bringup tfmini.launch.py
    ros2 launch pan_tilt_bringup tfmini.launch.py port:=/dev/ttyUSB0   # another adapter

Publishes sensor_msgs/Range on /tfmini/range (~100 Hz, metres) in frame tfmini_range_frame,
which comes from the URDF: run it next to home/view (or use all.launch.py, which includes
it) so RViz can place the reading on the robot.
Default port: our Waveshare FTDI USB cable, by its permanent name under /dev/serial/by-id/
(the name includes the cable's serial number, BG03FR7Q; another cable has another name: see
ros2_ws/README.md, "TFmini"). Not the Orin's header UART: its input pin doesn't work on our
board (same README section).
Wiring, checks and the meaning of inf/NaN readings: ros2_ws/README.md, "TFmini".
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# /dev/serial/by-id/... is a link that udev keeps pointing at whichever /dev/ttyUSB<n> the
# cable got, so the name stays right whatever order USB devices are plugged in.
PORT_DEFAULT = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG03FR7Q-if00-port0'


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'tfmini.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value=PORT_DEFAULT,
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
