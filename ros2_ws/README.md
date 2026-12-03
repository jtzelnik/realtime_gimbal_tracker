# ros2_ws — pan/tilt robot packages

Working draft. The ROS 2 Jazzy workspace for the two-axis STS3250 gimbal, its OAK-D S2 and
its TFmini Plus lidar.
How to build and run the container is in the top-level `README.md`; this file is about the
robot itself: what each package does, calibration, limits, commissioning, frames.

Build (inside the container):

```bash
cd /app/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Packages

| Package | Type | What it does |
|---|---|---|
| `pan_tilt_description` | URDF | Onshape-exported model: links, meshes, joint axes, camera + TFmini frames, and the `<ros2_control>` block (xacro args for port, IDs, directions) |
| `pan_tilt_hardware` | C++ plugin | ros2_control `SystemInterface` for the two STS3250 servos, using Feetech's SMS_STS serial code (vendored in `vendor/feetech/`) |
| `pan_tilt_bringup` | launch + config | **every launch file** and config, see below |
| `pan_tilt_tools` | Python nodes | `homing` (smooth startup move to zero, then exits) and `sliders` (Tk window to move yaw/pitch by hand); see its README |
| `tfmini_driver` | C++ node | reads the TFmini Plus lidar over its serial port, publishes `/tfmini/range`; see "TFmini" below |

Launch files (all in `pan_tilt_bringup/launch/`):

| File | Starts |
|---|---|
| `all.launch.py` | `home` + `oak` + `tfmini`: everything, sliders once homing is `READY` (`sliders:=false` / `show_rviz:=false` for headless, `tfmini:=false` without the lidar) |
| `home.launch.py` | robot_state_publisher, ros2_control (the servo plugin), both controllers, homing, RViz (`show_rviz`) |
| `sliders.launch.py` | the slider GUI |
| `oak.launch.py` | camera driver + the `oak_link -> oak` mount transform |
| `tfmini.launch.py` | lidar driver (`port:=...` if it's not on `/dev/ttyTHS1`) |
| `view.launch.py` | no motors: model, fake joint sliders (joint_state_publisher_gui), RViz |
| `monitor.launch.py` | for another machine: RViz (`monitor.rviz`, compressed images) + sliders, nothing else |

Config (`pan_tilt_bringup/config/`): `controllers.yaml` (controller manager + both
controllers), `homing.yaml` (homing speeds, tolerances, limits), `oak.yaml` (camera),
`tfmini.yaml` (lidar).

How `all.launch.py` sequences things: the homing node **exits** when it's done (0 =
`READY`, 1 = `FAULT`). `home.launch.py` watches for that exit and starts the sliders only on
a 0; on a fault it prints why and leaves the sliders off. The camera and lidar start right
away, in parallel with homing.

Joints: `yaw_joint` (pan, `base_link -> yaw_link`) and `pitch_joint` (tilt,
`yaw_link -> pitch_link`). Everything that talks to the controller uses the order
**`[yaw, pitch]`**.

---

## Servo calibration and signs

- Both STS3250s: mechanical zero at **2047 ticks**, **4096 ticks per revolution**.
- Conversions used by the plugin:

  `q_ros = direction * (ticks - 2047) * (2*pi/4096)`

  `ticks_goal = round(2047 + direction * q_command * 4096/(2*pi))`

- `direction` is +1 if increasing servo counts turn the joint the positive way about its
  URDF axis, -1 otherwise.
- Current values (defaults in `home.launch.py`, passed through by `all.launch.py`):

  | | yaw | pitch |
  |---|---|---|
  | servo ID | 1 | 2 |
  | direction | -1 | +1 |
  | serial port | `/dev/ttyACM0` | (same bus) |

  Override any of them on the command line, e.g.
  `ros2 launch pan_tilt_bringup all.launch.py yaw_direction:=1 serial_port:=/dev/ttyACM1`.
- The URDF's own xacro defaults are servo ID **-1** on purpose: if anything ever builds the
  hardware description without passing IDs, the plugin refuses to start instead of driving
  random servos. `home.launch.py` always passes the real ones.
- Bus: 1,000,000 baud (the plugin rejects anything else). Motion parameters from the URDF:
  `speed 0`, `acceleration 100` (Feetech units). As far as I know, speed 0 means "no speed
  limit" (servo maximum) in Feetech's convention — so smoothness comes from whoever sends
  the commands (the homing profile, the sliders), not from the servo.

## Limits — read this before commanding big moves

Right now every layer allows the full **±pi rad (±180 deg)**:

- URDF `<limit>` on both joints (`pan_tilt_description/urdf/pan_tilt.urdf.xacro`)
- the plugin's `min_rad` / `max_rad` params (same file, inside `<ros2_control>`)
- homing `lower_limits_rad` / `upper_limits_rad` (`pan_tilt_bringup/config/homing.yaml`)
- slider ranges (`pan_tilt_tools` sliders, params `yaw_min_rad` etc., default ±pi)

(The original commissioning setup used ±0.35 rad; that was widened.) These are software
numbers, not measured mechanical travel. There are no hard stops or e-stop in software —
check cable wrap and clearance. If you narrow the range, change **all four** places so
they agree. Also note the tick range is clamped to 0..4095, i.e. one turn around the zero;
no multi-turn.

---

## What the hardware plugin does

- **Configure**: opens the serial port, pings both IDs. Fails (and says which ID) if a
  servo doesn't answer.
- **Activate**: reads both actual positions, sets them as the commanded positions, sends
  them as the hold target, and only then enables torque. So it **holds wherever the gimbal
  is**; it does not jump to zero. Starting outside the limits is allowed (no jump).
- **Write**: only sends a new goal when the command actually changes; clamps changed
  commands to `[min_rad, max_rad]`.
- **Deactivate / shutdown / error**: torque off. The mechanism can then move under gravity,
  so support it.
- Reads/writes happen at the controller manager's rate: **25 Hz** (`controllers.yaml`).

Controllers (`config/controllers.yaml`):
- `joint_state_broadcaster` -> publishes measured angles on `/joint_states`
- `forward_position_controller` -> takes `std_msgs/Float64MultiArray` on
  `/forward_position_controller/commands`, data `[yaw_rad, pitch_rad]`, position interface

Jazzy specifics (from the Humble -> Jazzy migration of the original repo):
- `ros2_control_node` gets the URDF from the `/robot_description` **topic** published by
  `robot_state_publisher`, not as a parameter.
- The `forward_position_controller` spawner gets `--param-file controllers.yaml` explicitly;
  Jazzy controllers don't inherit the manager's parameters.

Useful while it's running:

```bash
ros2 control list_controllers          # both should be "active"
ros2 control list_hardware_interfaces  # yaw/pitch position command + state interfaces
ros2 topic echo /joint_states          # measured angles (Ctrl+C to stop)
ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.05, 0.0]}'
```
The last one sends one command: yaw to 0.05 rad (~2.9 deg), pitch to 0. `--once` publishes a
single message and exits. Send `[0.0, 0.0]` to go back.

---

## Homing

Part of `home.launch.py`: once the controllers are up, the `homing` node (`pan_tilt_tools`)
moves both axes smoothly from wherever they are to `[0.0, 0.0]`, checks they arrived
within ~1 deg (`READY`) or reports `FAULT: <reason>`, then exits. Settings in
`pan_tilt_bringup/config/homing.yaml` (max 1.0 rad/s and 1.0 rad/s², at least 2 s per move).
Details in `src/pan_tilt_tools/README.md`.

Note: it homes on **every** start of `home`/`all`. Make sure the path to zero is clear.

---

## Frames

From the URDF (`root` is the top of the tree):

```
root -> base_link -> yaw_link -> pitch_link -+- oak_link -> oak_rgb_optical_frame  (CAD)
                                             +- tfmini_link -> tfmini_range_frame
```

When `oak.launch.py` runs, the camera's calibrated frames hang off `oak_link` too (via
`oak_mount_tf`), see the camera section in the top-level README. `oak_rgb_optical_frame`
(CAD) and the driver's `oak_rgb_camera_optical_frame` (calibration) currently agree to
0 mm / 0 deg — but both start from the same CAD numbers, so a real-world check is still on
the to-do list. Same for `tfmini_range_frame`, which the lidar readings use.

In RViz: Fixed Frame = `root`; for the TF display set Marker Scale ~0.05, otherwise the
axes are bigger than the robot.

---

## TFmini (lidar)

Benewake **TFmini Plus**: a single-point time-of-flight rangefinder on `pitch_link`. It
measures one distance along its beam, 3.6 deg wide, 0.1–12 m (about 5 m on dark targets),
100 readings per second by default. Per the CAD it looks the same way as the camera:
`tfmini_range_frame`'s +x axis (the beam, by ROS convention for range sensors) is parallel
to the camera's optical axis, about 2 cm above it.

Driver: `tfmini_driver`, a small C++ node (`tfmini_node`). `tfmini.launch.py` starts it as
node `tfmini` with `config/tfmini.yaml`; `all.launch.py` includes it. The driver only
**reads**: it never sends anything to the sensor, so it can't change the sensor's settings.

### Wiring (Orin 40-pin header)

The sensor ships in UART (serial) mode at 115200 baud. Its signals are 3.3 V like the Orin's
header, so the wires go straight on, no level shifter:

| TFmini wire | What it is | Orin header pin |
|---|---|---|
| red | +5 V supply | 2 or 4 |
| black | ground | 6 |
| white | sensor **RX** (the sensor receives) | 8 (UART1 TX, the Orin sends) |
| blue or green | sensor **TX** (the sensor sends) | 10 (UART1 RX, the Orin receives) |

TX goes to RX in both directions; wiring like-to-like gives silence. Power off while
plugging, and count pins from the pin-1 marking on the board itself rather than from a
picture (diagrams online are sometimes drawn rotated): a wire slipped onto a 5 V pin can
damage the Orin's 3.3 V pins.

On JetPack 6, pins 8/10 are **`/dev/ttyTHS1`** (on JetPack 5 the same pins were
`ttyTHS0`). The container may open it because of the `c 240:* rmw` line in
`docker-compose.yml` (240 = the device's major number, see the top-level README).

### First check, without ROS (on the Orin host)

```bash
ls -l /dev/ttyTHS1
sudo stty -F /dev/ttyTHS1 115200 raw -echo
sudo timeout 1 cat /dev/ttyTHS1 | od -A n -t x1 | head -4
```

- `ls -l` should show `crw-rw---- 1 root dialout 240, 1 ...`. `c` = character device,
  `dialout` = an ordinary serial port nobody uses as a console (`tty` there would mean a
  login console is on it), `240, 1` = major and minor number.
- `stty` sets the port: `-F` names the device, `115200` the speed, `raw` passes bytes
  through untouched, `-echo` stops Linux from sending every received byte back out of TX,
  into the sensor. Nothing to undo: the driver sets its own settings when it opens the port.
- `cat` reads the raw bytes for 1 s (`timeout 1`); `od -A n -t x1` prints them as hex
  (no address column, one byte at a time); `head -4` keeps 4 lines.
- Expect `59 59` repeating every 9 bytes, e.g. `59 59 4b 00 a2 0b 60 09 ..`. Nothing at all =
  no data arriving (wiring, power: a powered TFmini shows a faint red glow in its lens).
  Bytes but never `59 59` = wrong speed.

### In ROS

```bash
ros2 launch pan_tilt_bringup tfmini.launch.py   # alone; or all.launch.py
ros2 topic hz /tfmini/range                     # expect ~100
ros2 topic echo /tfmini/range --field range     # metres; hold a hand in front of it
```

The driver logs `opened /dev/ttyTHS1 at 115200 baud`, then `receiving data: distance ...,
strength ..., sensor at ... degC` on the first good reading. If the port is open but nothing
valid arrives it says so every 5 s, with the wiring to check.

`/tfmini/range` is a `sensor_msgs/Range`, published **Best Effort** (late readings are
dropped, not resent), in `tfmini_range_frame`. RViz: the `TFmini` display (a green cone along
the beam) is in both `pan_tilt.rviz` and `monitor.rviz`; any new Range display must be set
to Reliability Best Effort, or it gets no data.

What `range` means (REP 117, the ROS convention; `ros2 topic echo` prints `.inf` / `.nan`):

| value | meaning |
|---|---|
| a number | valid reading, metres |
| `inf` | nothing usable: return weaker than `min_strength`, or farther than `max_range` |
| `-inf` | closer than `min_range` (the sensor's 0–10 cm blind zone) |
| `nan` | invalid: the sensor saturated (strength 65535, return too strong to measure, e.g. a very reflective surface) |

Anything consuming the topic (the tracker) has to skip `inf`/`nan`, not do math with them.

Timestamps are when the reading's last byte arrived on the Orin (the 9 bytes take ~0.8 ms at
115200). The sensor's own internal delay isn't in there; measure it later against the camera.

Settings (`config/tfmini.yaml`): `baud_rate`, `frame_id`, `field_of_view`, `min_range`,
`max_range`, `min_strength`, `meters_per_count`. The port is the launch argument `port`
(`tfmini_port` in `all.launch.py`).

### Problems

| Symptom | Cause / fix |
|---|---|
| `cannot open /dev/ttyTHS1: No such file or directory` | not on the Orin, or another JetPack: `ls /dev/ttyTHS*` on the host |
| `cannot open /dev/ttyTHS1: Operation not permitted` | the container isn't allowed that device: the `c 240:* rmw` rule is missing or the container wasn't recreated after adding it; also check the major number with `ls -l` |
| `cannot open ...: Permission denied` (outside the container) | your user isn't in `dialout`; doesn't apply in the container, which runs as root |
| `no valid data ... checksum errors: 0` | no bytes at all: TX/RX swapped, no power, or pins 8/10 not set to UART. Only then: `sudo /opt/nvidia/jetson-io/jetson-io.py` -> Configure 40-pin header |
| `no valid data ... checksum errors: <rising>` | bytes arrive but don't make frames: wrong `baud_rate` |
| readings fine, cone not visible in RViz | the frame needs the robot's TF: run with `home`/`view`/`all`; Fixed Frame `root` |

### Later

- **1000 readings/s.** The sensor can do it, but it has to be told (a command, then a
  "save settings" command), and at 115200 baud 1000 frames/s use ~78% of the line, so raise
  the baud rate first. The driver doesn't send commands yet.
- Check the mount against reality: the laser dot, the camera and the TFmini all see the same
  point, which gives the TFmini's real position and aim.

---

## Commissioning checklist (new servos / reassembly)

1. Power off, check wiring. Support the mechanism — it can drop when torque is off.
2. Waveshare board connected and powered; it shows up as `/dev/ttyACM0`
   (`ls -l /dev/ttyACM0` inside the container -> a `crw...166, 0` line). Close anything else
   using the port (Feetech's tool, an old native ROS session).
3. Servo IDs unique and known (currently yaw 1, pitch 2).
4. `ros2 launch pan_tilt_bringup view.launch.py` first: move the GUI sliders and check the
   model's axes and the camera/TFmini frames look right. No hardware involved.
5. Clear the path to the mechanical zero (2047 ticks on both servos), then
   `ros2 launch pan_tilt_bringup home.launch.py`. It should log
   `Servo torque enabled; holding measured positions (not commanding zero)`, then homing
   moves both axes to zero and says `READY`. (Homing to zero lands on tick 2047 whatever
   the `direction` signs are, so a wrong sign doesn't send it the wrong way here.)
6. Small test move (the `ros2 topic pub ... [0.05, 0.0]` above) on each axis; check the
   real gimbal turns the same way as the model in RViz. If not, flip that joint's
   `direction`.
7. Only then: big moves, sliders, `all.launch.py`.

---

## Notes

- The Feetech SMS_STS source in `pan_tilt_hardware/vendor/feetech/` keeps its original
  notices; check its license before making this repo public.
- `package.xml` maintainer fields are still placeholders (`maintainer@example.com`).
- History: these packages started as the `pan_tilt_ros2` repo (Onshape URDF + Feetech code
  from the HOPEJr project), were migrated from Humble to Jazzy there, and moved here once the
  camera and the vision stack had to live in the same container. That repo is retired.
