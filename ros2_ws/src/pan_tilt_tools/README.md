# pan_tilt_tools — homing + sliders

The two Python nodes for the pan/tilt. Both are just clients of the running hardware
stack: they read `/joint_states` and send goals to the `forward_position_controller`. They
don't open the serial port or touch calibration. You normally start them through
`pan_tilt_bringup`'s launch files, not directly:

| Node (executable) | Started by | What it does |
|---|---|---|
| `homing` | `home.launch.py` (and so `all.launch.py`) | moves both axes smoothly to home once the controllers are up, then exits |
| `sliders` | `sliders.launch.py`, `all.launch.py` after homing, or `monitor.launch.py` on another machine | Tk window to move yaw/pitch by hand, plus a laser on/off checkbox |

(`ros2 run pan_tilt_tools homing` / `ros2 run pan_tilt_tools sliders` also work, but
homing then runs without its `homing.yaml` settings.)

`python3-tk` for the slider window is already in the Docker image.

---

## homing

Settings: `pan_tilt_bringup/config/homing.yaml` (node name `pan_tilt_homing`).

1. waits until `/joint_states` is live and `forward_position_controller` is active
   (`WAITING`; gives up after 30 s)
2. plans a smooth quintic move (zero velocity + acceleration at both ends) from wherever
   the axes are to `home_positions_rad` (`[0.0, 0.0]`), max 1.0 rad/s and 1.0 rad/s²,
   at least 2 s, commands at 25 Hz (`HOMING: from yaw=..., pitch=...`)
3. checks both joints are within 0.0175 rad (~1 deg) of home and stay there 0.5 s
   (`READY`), otherwise `FAULT: <reason>` (e.g. a timeout or stale joint feedback; on a
   fault mid-move it sends one "hold where you are" command)
4. **exits**: code 0 after `READY`, 1 after `FAULT`. `home.launch.py` watches for that exit
   to start the sliders only after a good home (`start_sliders:=true`, which
   `all.launch.py` sets).

Status lines also go out on `/pan_tilt_homing/status` (while the node runs).

After it exits, the controller keeps holding the last commanded position — exiting doesn't
release the motors.

---

## sliders

```bash
ros2 launch pan_tilt_bringup sliders.launch.py
```
It only talks to topics, so it can run on a different machine than the motors (the laptop,
via `monitor.launch.py`, while the Orin runs headless).
Needs the motors running (`home.launch.py`) and should start after homing says `READY` —
if started earlier, the sliders initialise to the pre-homing pose, and pressing Move would
send the gimbal back there. The window needs display access (see the top-level README if
you get "couldn't connect to display").

Behavior:

- **Startup**: waits until both `yaw_joint` and `pitch_joint` show up in `/joint_states`,
  sets both sliders to the measured angles, and sends **nothing** on its own.
- Sliders are in **degrees**; commands go out in radians.
- **Move to targets**: publishes one `std_msgs/msg/Float64MultiArray` to
  `/forward_position_controller/commands`, data `[yaw_rad, pitch_rad]`.
- **Live control** (checkbox): publishes while you drag, at most every 80 ms (~12.5 Hz).
  Not a velocity limit — the servo goes to each new target as fast as its speed/acceleration
  settings allow (see `ros2_ws/README.md`).
- **Copy actual → targets**: resets the sliders to the current measured angles without
  moving anything.
- Commands are blocked if joint feedback is older than 1 s, or if the measured position is
  outside the slider limits (rather than clamping, which could make the other axis jump).
- Closing the window stops *new* commands; a move already sent still finishes. No e-stop
  here — don't treat this as a safety control.
- **Laser** (checkbox, starts unticked; works without joint feedback): while ticked, publishes
  `true` on `/laser/enable` every 40 ms, which keeps `laser_driver`'s 200 ms dead-man fed.
  Unticking sends `false` at once; closing the window sends `false` too. If the window
  freezes or the network drops, the messages stop and the driver switches the laser off
  within ~0.2 s. The label on the right shows `/laser/state` (what the ESP32 reports), or
  `Laser driver: not seen` if no laser driver is running. Over Wi-Fi (the laptop) a stall of
  more than 200 ms makes the laser blink off; that's the dead-man working. The physical kill
  switch still overrides all of this.
- Each GUI tick (40 ms) handles every ROS message that arrived since the last one, so the
  laser state and joint feedback don't queue up behind each other.

Limits: ROS parameters `yaw_min_rad`, `yaw_max_rad`, `pitch_min_rad`, `pitch_max_rad`,
default ±pi (±180 deg). Keep them in line with the URDF, hardware and homing limits — the
list of places is in `ros2_ws/README.md` ("Limits"). Narrower sliders for one run:

```bash
ros2 run pan_tilt_tools sliders --ros-args -p yaw_min_rad:=-0.5 -p yaw_max_rad:=0.5
```
`--ros-args -p name:=value` sets a node parameter for this run only.
