# pan_tilt_teleop — yaw/pitch sliders

A small Tk window for moving the two STS3250 axes by hand. It's just a client of the
already-running hardware stack: it reads `/joint_states` and sends goals to the
`forward_position_controller`. It doesn't open the serial port or touch calibration.

Part of this workspace now (built with the rest by `colcon build`); `python3-tk` is already
in the Docker image.

## Run

With the hardware running in one terminal (`hardware.launch.py`, or `home.launch.py` —
in that case wait for `READY`), in another container terminal:

```bash
ros2 run pan_tilt_teleop sliders
```

It's an executable, so `ros2 run`, not `ros2 launch`. The window needs display access
(see the top-level README if you get "couldn't connect to display").

## Behavior

- **Startup**: waits until both `yaw_joint` and `pitch_joint` show up in `/joint_states`,
  sets both sliders to the measured angles, and sends **nothing** on its own.
- Sliders are in **degrees**; commands go out in radians.
- **Move to targets**: publishes one `std_msgs/msg/Float64MultiArray` to
  `/forward_position_controller/commands`, data `[yaw_rad, pitch_rad]`.
- **Live control** (checkbox): publishes while you drag, at most every 80 ms (~12.5 Hz).
  This is not a velocity limit — the servo goes to each new target as fast as its
  speed/acceleration settings allow (see `ros2_ws/README.md`).
- **Copy actual → targets**: resets the sliders to the current measured angles without
  moving anything.
- Commands are blocked if joint feedback is older than 1 s, or if the measured position is
  outside the slider limits (rather than clamping, which could make the other axis jump).
- Closing the window stops *new* commands; a move already sent still finishes. There's no
  e-stop here — don't treat this as a safety control.

## Limits

ROS parameters `yaw_min_rad`, `yaw_max_rad`, `pitch_min_rad`, `pitch_max_rad`, default
±pi (±180 deg). Keep them in line with the URDF, hardware and homing limits — the list of
places is in `ros2_ws/README.md` ("Limits"). To run with narrower sliders, e.g.:

```bash
ros2 run pan_tilt_teleop sliders --ros-args -p yaw_min_rad:=-0.5 -p yaw_max_rad:=0.5
```

`--ros-args -p name:=value` sets a node parameter for this run only.
