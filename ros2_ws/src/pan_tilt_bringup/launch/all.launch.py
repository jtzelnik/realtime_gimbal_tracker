"""Everything on the robot: motors + homing, camera, lidar, laser. No windows by default.

    ros2 launch pan_tilt_bringup all.launch.py

Default = headless (the Orin with no monitor): watch and drive it from the laptop with
monitor.launch.py (RViz + sliders). On a machine with a screen, for windows here too:
    ros2 launch pan_tilt_bringup all.launch.py show_rviz:=true sliders:=true

= home.launch.py (start_sliders:=true) + oak.launch.py + tfmini.launch.py + laser.launch.py.
The camera, lidar and laser driver start in parallel with homing; the sliders (if on) only
after a successful home. The laser driver only holds the laser off until something publishes
/laser/enable. Ctrl+C stops all of it. Arguments: show_rviz and sliders (both default false),
tfmini (default true; false = no lidar driver), tfmini_port (default: our FTDI USB cable),
laser (default true; false = no laser driver, e.g. on the laptop, where the laser's ESP32
isn't plugged in), laser_port (default: the ESP32's USB chip), plus the hardware ones from
home.launch.py (serial_port, yaw_servo_id, ...), passed through.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

PASS_THROUGH = {
    'serial_port': '/dev/ttyACM0',
    'yaw_servo_id': '1',
    'pitch_servo_id': '2',
    'yaw_direction': '-1',
    'pitch_direction': '1',
    'show_rviz': 'false',   # headless by default (home.launch.py's own default stays true)
}
# not passed through under the same name: becomes home.launch.py's start_sliders
SLIDERS_DEFAULT = 'false'
# the lidar's port is called tfmini_port here (serial_port is the servo bus); it becomes
# tfmini.launch.py's port. Default: the FTDI USB cable by its permanent name (tfmini.launch.py)
TFMINI_PORT_DEFAULT = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG03FR7Q-if00-port0'
# the laser ESP32's port, likewise: becomes laser.launch.py's port (default as there)
LASER_PORT_DEFAULT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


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
    args.append(DeclareLaunchArgument('laser', default_value='true',
                                      description='start the laser on/off driver (ESP32)'))
    args.append(DeclareLaunchArgument('laser_port', default_value=LASER_PORT_DEFAULT,
                                      description='serial port of the laser ESP32'))
    home_args = {k: LaunchConfiguration(k) for k in PASS_THROUGH}
    home_args['start_sliders'] = LaunchConfiguration('sliders')
    return LaunchDescription(args + [
    IncludeLaunchDescription(
        launch_file('home.launch.py'),
        launch_arguments=home_args.items()
    ),

    # IncludeLaunchDescription(launch_file('oak.launch.py')),

    IncludeLaunchDescription(
        launch_file('tfmini.launch.py'),
        launch_arguments={
            'port': LaunchConfiguration('tfmini_port')
        }.items(),
        condition=IfCondition(LaunchConfiguration('tfmini'))
    ),

    IncludeLaunchDescription(
        launch_file('laser.launch.py'),
        launch_arguments={
            'port': LaunchConfiguration('laser_port')
        }.items(),
        condition=IfCondition(LaunchConfiguration('laser'))
    ),

    Node(
        package="pan_tilt_perception",
        executable="perception_node",
        name="perception_node",
        output="screen",
        parameters=[{
            "engine_path": "/app/models/yolo26/remote26s_r5.engine",
            # "engine_path": "/app/models/yolov5/yolov5s.engine",   # with -DUSE_YOLO26=OFF
            "frame_id": "oak_rgb_optical_frame",   # colour camera: detection + aligned depth
            "confidence_threshold": 0.5,
            "iou_threshold": 0.45,
        }],
    ),

    Node(package='pan_tilt_perception', executable='aim_node', name='aim_node',
         prefix='taskset -c 5',
         parameters=[{'enable': True}], output='screen'),

    Node(package='pan_tilt_perception', executable='tracker_node',
         prefix='taskset -c 5')
])