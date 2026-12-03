"""Everything: motors + homing, camera, lidar, and the slider GUI once homing is READY.

    ros2 launch pan_tilt_bringup all.launch.py

= home.launch.py (start_sliders:=true) + oak.launch.py + tfmini.launch.py.
The camera and lidar start in parallel with homing; the sliders only after a successful home.
Ctrl+C stops all of it. Arguments: show_rviz and sliders (both default true), tfmini
(default true; false = no lidar driver) and tfmini_port (default: our FTDI USB cable), plus the
hardware ones from home.launch.py (serial_port, yaw_servo_id, ...), which are passed through.

Headless (the Orin with no monitor), watching from the laptop with monitor.launch.py:
    ros2 launch pan_tilt_bringup all.launch.py show_rviz:=false sliders:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

PASS_THROUGH = {
    'serial_port': '/dev/ttyACM0',
    'yaw_servo_id': '1',
    'pitch_servo_id': '2',
    'yaw_direction': '-1',
    'pitch_direction': '1',
    'show_rviz': 'true',
}
# not passed through under the same name: becomes home.launch.py's start_sliders
SLIDERS_DEFAULT = 'true'
# the lidar's port is called tfmini_port here (serial_port is the servo bus); it becomes
# tfmini.launch.py's port. Default: the FTDI USB cable by its permanent name (tfmini.launch.py)
TFMINI_PORT_DEFAULT = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG03FR7Q-if00-port0'


def generate_launch_description():
    launch_file = lambda name: PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'launch', name]))
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in PASS_THROUGH.items()]
    args.append(DeclareLaunchArgument('sliders', default_value=SLIDERS_DEFAULT,
                                      description='start the slider GUI after homing'))
    args.append(DeclareLaunchArgument('tfmini', default_value='true',
                                      description='start the TFmini lidar driver'))
    args.append(DeclareLaunchArgument('tfmini_port', default_value=TFMINI_PORT_DEFAULT,
                                      description='serial port of the TFmini'))
    home_args = {k: LaunchConfiguration(k) for k in PASS_THROUGH}
    home_args['start_sliders'] = LaunchConfiguration('sliders')
    return LaunchDescription(args + [
        IncludeLaunchDescription(launch_file('home.launch.py'),
                                 launch_arguments=home_args.items()),
        IncludeLaunchDescription(launch_file('oak.launch.py')),
        IncludeLaunchDescription(launch_file('tfmini.launch.py'),
                                 launch_arguments={'port': LaunchConfiguration('tfmini_port')}.items(),
                                 condition=IfCondition(LaunchConfiguration('tfmini'))),
    ])
