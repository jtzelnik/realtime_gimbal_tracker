# STS3250 yaw/pitch sliders — ROS 2 Jazzy, Ubuntu 24.04

This is a standalone add-on package, NOT a replacement for the user's current pan_tilt_bringup or hardware package. Preserve the existing hardware launch file, servo IDs, signed joint directions, and zero calibration.

Requires desktop Ubuntu 24.04 with ROS 2 Jazzy, `python3-tk`, `rclpy`, `sensor_msgs`, and `std_msgs`.

## Install into the CURRENT working ROS workspace

1. Unzip `pan_tilt_teleop.zip` somewhere temporary.
2. Move the extracted `pan_tilt_teleop` directory into your existing ROS workspace `pan_tilt_ros2/src/` next to `pan_tilt_bringup`.
3. In a terminal, run:

```bash
sudo apt install python3-tk
cd /path/to/your/pan_tilt_ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select pan_tilt_teleop
source install/setup.bash
```

4. Keep your current `ros2 launch pan_tilt_bringup hardware.launch.py ...` running, since it already loads the working controller.
5. Open a second terminal and run:

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/your/pan_tilt_ros2/install/setup.bash
ros2 run pan_tilt_teleop sliders
```

## Behavior

- Startup: waits for both `yaw_joint` and `pitch_joint` in `/joint_states`; initializes both sliders to measured angles and sends **nothing** automatically.
- `Move to targets`: publishes one `std_msgs/msg/Float64MultiArray` to `/forward_position_controller/commands`, data `[yaw_rad, pitch_rad]` matching the configured controller joints.
- `Live control`: publishes while a slider is moved, limited to at most approximately 12.5 Hz. **This does not implement a hardware velocity limit**; the servo's speed/acceleration registers and driver still control motion.
- `Copy actual → targets`: resets GUI sliders to current readings without commanding a move.
- Default slider limits are ±0.35 rad, matching the provisional commissioning limits in the supplied URDF. Joint state feedback must be current (< 1 s) and within this range before any commands can be sent.
- Close the GUI to stop sending commands. A previously sent target is **not cancelled** by closing the window. There is no emergency stop functionality.

## Adjust slider limits later

Only after establishing real mechanical limits, update the URDF, hardware limits and GUI parameters consistently. The GUI accepts ROS parameters `yaw_min_rad`, `yaw_max_rad`, `pitch_min_rad`, and `pitch_max_rad`, each defaulting to ±0.35.

**Important:** If your robot starts beyond these provisional limits, the GUI intentionally disables movement rather than clamping the other axis to a new target (which could cause a jump). The hardware itself still holds the measured startup position. Do not use the GUI as a substitute for independent safety controls.
