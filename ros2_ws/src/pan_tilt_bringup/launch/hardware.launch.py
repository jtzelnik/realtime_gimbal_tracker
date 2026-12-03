from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    names = {
        'serial_port': '/dev/ttyACM0',
        'yaw_servo_id': '1',
        'pitch_servo_id': '2',
        'yaw_direction': '-1',
        'pitch_direction': '1',
        'show_rviz': 'true',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in names.items()]
    model = PathJoinSubstitution([
        FindPackageShare('pan_tilt_description'), 'urdf', 'pan_tilt.urdf.xacro'])
    tokens = [FindExecutable(name='xacro'), ' ', model, ' use_hardware:=true']
    for key in names:
        if key == 'show_rviz':
            continue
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
    ])
