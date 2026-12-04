"""Start the laser on/off driver (laser_driver) with this robot's settings (config/laser.yaml).

    ros2 launch pan_tilt_bringup laser.launch.py
    ros2 launch pan_tilt_bringup laser.launch.py port:=/dev/ttyUSB1   # another port

Talks to the ESP32 that switches the laser (firmware/laser_esp32, on USB). It keeps the laser
off from the moment it starts.
  /laser/enable (std_msgs/Bool, in):  true turns it on, but only for 200 ms; keep sending
                                      true (e.g. every frame) to keep it on
  /laser/state  (std_msgs/Bool, out): what the ESP32 reports its pin doing
Try it:  ros2 topic pub -r 20 /laser/enable std_msgs/msg/Bool "{data: true}"   (Ctrl+C = off)
all.launch.py includes it. Default port: the ESP32 board's CP2102 USB chip by its permanent
name under /dev/serial/by-id/ (another board may have another name: see ros2_ws/README.md,
"Laser"). Circuit, flashing and safety notes: same section.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# /dev/serial/by-id/... is a link that udev keeps pointing at whichever /dev/ttyUSB<n> the
# board got, so the name stays right whatever order USB devices are plugged in. 0001 is the
# serial number most CP2102 boards report.
PORT_DEFAULT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'laser.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value=PORT_DEFAULT,
                              description='serial port of the laser ESP32'),
        Node(
            package='laser_driver',
            executable='laser_node',
            # node name = topic prefix (/laser/enable, /laser/state) and the key in laser.yaml
            name='laser',
            # later entries override earlier ones: the launch argument beats the YAML
            parameters=[params, {'port': LaunchConfiguration('port')}],
            output='screen',
        ),
    ])
