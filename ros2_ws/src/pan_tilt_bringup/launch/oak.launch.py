"""Start the OAK-D S2 camera driver with this robot's settings (config/oak.yaml).

Run it next to home.launch.py or view.launch.py (all.launch.py includes it): those publish
the robot's TF (including oak_link). This file attaches the camera's frames to oak_link.
Only one program can use the camera at a time.

Topics: /oak/rgb/image_raw, /oak/stereo/image_raw (depth, mm, aligned to RGB),
/oak/*/camera_info, /oak/imu/data. Details in the top-level README ("The camera in ROS").
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('pan_tilt_bringup'), 'config', 'oak.yaml'])
    return LaunchDescription([
        Node(
            package='depthai_ros_driver_v3',
            executable='driver_node',
            # the node name becomes the prefix of every topic (/oak/...) and frame (oak_...)
            name='oak',
            parameters=[params],
            output='screen',
        ),
        # Where the camera sits on the robot: oak_link (camera body link in the pan/tilt URDF)
        # -> oak (the driver's base frame, x forward / z up; its RGB, left, right and IMU
        # frames hang off it). Derived from the URDF's CAD frame oak_link -> oak_rgb_optical_frame:
        # position = that frame's position, rotation = yaw -90 degrees (the camera looks along
        # oak_link's -y axis). Starting estimate; check with
        #   ros2 run tf2_ros tf2_echo oak_rgb_optical_frame oak_rgb_camera_optical_frame
        # (should be ~0 translation, ~0 rotation).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='oak_mount_tf',
            arguments=[
                '--x', '-0.0375', '--y', '-0.0206', '--z', '0.0048',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '-1.5708',
                '--frame-id', 'oak_link', '--child-frame-id', 'oak',
            ],
            output='screen',
        ),
    ])
