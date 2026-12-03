from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    model = PathJoinSubstitution([
        FindPackageShare('pan_tilt_description'), 'urdf', 'pan_tilt.urdf.xacro'])
    description = Command([FindExecutable(name='xacro'), ' ', model])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([
                 FindPackageShare('pan_tilt_description'), 'rviz', 'pan_tilt.rviz'])], output='screen')
    ])
