"""Start the motors and home them.

    ros2 launch pan_tilt_bringup home.launch.py

Starts, in order of what depends on what:
  robot_state_publisher  URDF (with the ros2_control block) -> /robot_description + TF
  ros2_control_node      loads pan_tilt_hardware: opens the servo port, pings both IDs,
                         holds the current pose, then enables torque
  spawners               joint_state_broadcaster (/joint_states) and
                         forward_position_controller (/forward_position_controller/commands)
  homing                 smoothly moves both axes to home (config/homing.yaml), then exits
                         (0 = READY, 1 = FAULT)
  rviz2                  if show_rviz:=true (default)

Arguments (name:=value on the command line), defaults below: serial_port, yaw_servo_id,
pitch_servo_id, yaw_direction, pitch_direction, show_rviz, start_sliders.
start_sliders:=true starts the slider GUI once homing reports READY (all.launch.py does
this); if homing faults, the sliders are not started.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# hardware settings passed into the URDF's <ros2_control> block (see ros2_ws/README.md)
HARDWARE_ARGS = {
    'serial_port': '/dev/ttyACM0',
    'yaw_servo_id': '1',
    'pitch_servo_id': '2',
    'yaw_direction': '-1',
    'pitch_direction': '1',
}


def _homing_then_sliders(context):
    """Start the homing node; when it exits, start the sliders if it reached READY.

    start_sliders is read here (while this file is being processed) and remembered, so it
    still has the right value when homing finishes later, also when this file is included
    from all.launch.py.
    """
    start_sliders = LaunchConfiguration('start_sliders').perform(context).lower() in ('true', '1', 'yes')
    homing = Node(
        package='pan_tilt_tools',
        executable='homing',
        name='pan_tilt_homing',
        parameters=[PathJoinSubstitution([
            FindPackageShare('pan_tilt_bringup'), 'config', 'homing.yaml'])],
        output='screen',
    )

    def after_homing(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg='Homing did not reach READY (see the FAULT above); '
                                'sliders not started. Motors still hold their last command.')]
        if start_sliders:
            return [
                LogInfo(msg='Homing READY, starting the slider GUI.'),
                Node(package='pan_tilt_tools', executable='sliders', output='screen'),
            ]
        return [LogInfo(msg='Homing READY. Sliders: ros2 launch pan_tilt_bringup sliders.launch.py')]

    return [homing, RegisterEventHandler(OnProcessExit(target_action=homing, on_exit=after_homing))]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in HARDWARE_ARGS.items()]
    args += [
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('start_sliders', default_value='false'),
    ]

    model = PathJoinSubstitution([
        FindPackageShare('pan_tilt_description'), 'urdf', 'pan_tilt.urdf.xacro'])
    tokens = [FindExecutable(name='xacro'), ' ', model, ' use_hardware:=true']
    for key in HARDWARE_ARGS:
        tokens += [' ', key, ':=', LaunchConfiguration(key)]
    description = Command(tokens)

    controllers = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'controllers.yaml'])

    return LaunchDescription(args + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             # Jazzy controller_manager subscribes to robot_description from robot_state_publisher.
             # Do not pass robot_description directly as a controller_manager parameter.
             parameters=[controllers], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             # Jazzy controllers do not inherit the manager's global ROS arguments.
             # Supply controller-specific YAML directly to the spawner.
             arguments=['forward_position_controller', '--controller-manager', '/controller_manager',
                        '--param-file', controllers],
             output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('show_rviz')),
             arguments=['-d', PathJoinSubstitution([
                 FindPackageShare('pan_tilt_description'), 'rviz', 'pan_tilt.rviz'])], output='screen'),
        OpaqueFunction(function=_homing_then_sliders),
    ])
