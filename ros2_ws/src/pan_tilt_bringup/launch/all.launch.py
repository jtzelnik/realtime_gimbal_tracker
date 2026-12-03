"""Everything: motors + homing, camera, and the slider GUI once homing is READY.

    ros2 launch pan_tilt_bringup all.launch.py

= home.launch.py (start_sliders:=true) + oak.launch.py.
The camera starts in parallel with homing; the sliders only after a successful home.
Ctrl+C stops all of it. Arguments: show_rviz and sliders (both default true), plus the
hardware ones from home.launch.py (serial_port, yaw_servo_id, ...), which are passed through.

Headless (the Orin with no monitor), watching from the laptop with monitor.launch.py:
    ros2 launch pan_tilt_bringup all.launch.py show_rviz:=false sliders:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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



def generate_launch_description():
    launch_file = lambda name: PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'launch', name]))
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in PASS_THROUGH.items()]
    args.append(DeclareLaunchArgument('sliders', default_value=SLIDERS_DEFAULT,
                                      description='start the slider GUI after homing'))
    home_args = {k: LaunchConfiguration(k) for k in PASS_THROUGH}
    home_args['start_sliders'] = LaunchConfiguration('sliders')
    return LaunchDescription(args + [
        IncludeLaunchDescription(launch_file('home.launch.py'),
                                 launch_arguments=home_args.items()),
        IncludeLaunchDescription(launch_file('oak.launch.py')),
    ])
