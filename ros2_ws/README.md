# ros2_ws — pan/tilt robot packages

Working draft. The ROS 2 Jazzy workspace for the two-axis STS3250 gimbal, its OAK-D S2, its
TFmini Plus lidar and its laser.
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
| `laser_driver` | C++ node | switches the laser through an ESP32 on USB (its firmware: `firmware/laser_esp32/` at the repo root), with dead-man timeouts: `/laser/enable` in, `/laser/state` out; see "Laser" below |

Launch files (all in `pan_tilt_bringup/launch/`):

| File | Starts |
|---|---|
| `all.launch.py` | `home` + `oak` + `tfmini` + `laser`: everything, headless by default (`show_rviz:=true` / `sliders:=true` for windows here; sliders once homing is `READY`), `tfmini:=false` without the lidar, `laser:=false` without the laser driver) |
| `home.launch.py` | robot_state_publisher, ros2_control (the servo plugin), both controllers, homing, RViz (`show_rviz`) |
| `sliders.launch.py` | the slider GUI |
| `oak.launch.py` | camera driver + the `oak_link -> oak` mount transform |
| `tfmini.launch.py` | lidar driver, on the FTDI USB cable (`port:=...` for another port) |
| `laser.launch.py` | laser on/off driver, talking to the ESP32 (`port:=...` for another port) |
| `view.launch.py` | no motors: model, fake joint sliders (joint_state_publisher_gui), RViz |
| `monitor.launch.py` | for another machine: RViz (`monitor.rviz`, compressed images) + sliders, nothing else |

Config (`pan_tilt_bringup/config/`): `controllers.yaml` (controller manager + both
controllers), `homing.yaml` (homing speeds, tolerances, limits), `oak.yaml` (camera),
`tfmini.yaml` (lidar), `laser.yaml` (laser dead-man timeout).

How `all.launch.py` sequences things: the homing node **exits** when it's done (0 =
`READY`, 1 = `FAULT`). `home.launch.py` watches for that exit and starts the sliders only on
a 0; on a fault it prints why and leaves the sliders off. The camera, lidar and laser driver
start right away, in parallel with homing (the laser driver just holds the laser off).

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

### Wiring (USB cable)

The sensor talks UART (serial) at 115200 baud with 3.3 V signals. It's connected through a
**Waveshare "Industrial USB TO TTL (C)" cable** (FTDI FT232RNL chip) plugged into one of the
Orin's USB ports, not through the Orin's own header UART (see "Why not the header UART"
below).

- **Set the cable's switch to 3.3 V** before connecting anything. At 5 V it would drive 5 V
  into the sensor's input.
- The cable's VCC wire follows that switch, so at 3.3 V it can't power the sensor (it needs
  5 V). The sensor is powered from the Orin header instead; leave the cable's VCC, RTS and
  CTS wires unconnected.
- Both the sensor's and the cable's wires end in female plugs: join them with male-to-male
  jumpers.
- No extra ground wire is needed: the USB cable already joins the cable's ground to the
  Orin's.

| TFmini wire | What it is | Goes to |
|---|---|---|
| red | +5 V supply | Orin header pin 2 (or 4) |
| black | ground | Orin header pin 6 |
| white | sensor **RX** (the sensor receives) | cable **TXD** |
| green | sensor **TX** (the sensor sends) | cable **RXD** |

TX goes to RX in both directions; wiring like-to-like gives silence. Power the Orin off
while moving wires on its header, and count pins from the pin-1 marking on the board itself
(a wire slipped onto a 5 V pin can damage the Orin).

The cable shows up as `/dev/ttyUSB0` (the number depends on plug-in order), and always as
`/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BG03FR7Q-if00-port0`. That name is a link udev
keeps pointing at the right `ttyUSB` number. `BG03FR7Q` is this cable's serial number, so a
different cable has a different name: list them with `ls -l /dev/serial/by-id/` and pass it
as `port:=...` (or change the default in `tfmini.launch.py` and `all.launch.py`). The
container may open it because of the `c 188:* rmw` rule (188 = USB-serial devices).

The driver asks the FTDI chip for its minimum receive latency when it opens the port. By
default FTDI chips collect incoming bytes for up to 16 ms before passing them on, which
would add up to 16 ms of delay and jitter to every reading; low-latency mode makes that 1 ms.
The driver says `(USB low-latency mode on)` when it worked. Check from the Orin host while
it runs: `cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer` prints `1` (default `16`).

### First check, without ROS (on the Orin host)

```bash
ls -l /dev/serial/by-id/
sudo stty -F /dev/ttyUSB0 115200 raw -echo
sudo timeout 1 cat /dev/ttyUSB0 | od -A n -t x1 | head -4
```

- `ls -l /dev/serial/by-id/` lists the permanent names of the USB serial devices and which
  `ttyUSB`/`ttyACM` each points to. Expect the FTDI line `... -> ../../ttyUSB0` (the
  servo board is the `usb-1a86_USB_Single_Serial_...` one, `-> ../../ttyACM0`).
- `stty` sets the port: `-F` names the device, `115200` the speed, `raw` passes bytes
  through untouched, `-echo` stops Linux from sending every received byte back out of TX,
  into the sensor. Nothing to undo: the driver sets its own settings when it opens the port.
- `cat` reads the raw bytes for 1 s (`timeout 1`); `od -A n -t x1` prints them as hex
  (no address column, one byte at a time); `head -4` keeps 4 lines.
- Expect `59 59` repeating every 9 bytes. A real first reading:
  `59 59 d3 00 a7 16 08 0a 54` = header, 0x00d3 = 211 cm, strength 0x16a7 = 5799, chip
  temperature 0x0a08 / 8 - 256 = 65 degC, checksum 0x54 (low byte of the sum of the first 8).
  Nothing at all = no data arriving (wiring, power: a powered TFmini shows a faint red glow in
  its lens). Bytes but never `59 59` = wrong speed, or the cable's switch on 5 V.

### In ROS

```bash
ros2 launch pan_tilt_bringup tfmini.launch.py   # alone; or all.launch.py
ros2 topic hz /tfmini/range                     # expect ~100
ros2 topic echo /tfmini/range --field range     # metres; hold a hand in front of it
```

The driver logs `opened /dev/serial/by-id/... at 115200 baud (USB low-latency mode on)`,
then `receiving data: distance ..., strength ..., sensor at ... degC` on the first good
reading. If the port is open but nothing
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

Timestamps are when the reading's last byte arrived on the Orin: the 9 bytes take ~0.8 ms
at 115200, plus up to ~1 ms in the USB cable (low-latency mode). The sensor's own internal
delay isn't in there; measure it later against the camera.

Settings (`config/tfmini.yaml`): `baud_rate`, `frame_id`, `field_of_view`, `min_range`,
`max_range`, `min_strength`, `meters_per_count`. The port is the launch argument `port`
(`tfmini_port` in `all.launch.py`).

### Problems

| Symptom | Cause / fix |
|---|---|
| `cannot open /dev/serial/by-id/...: No such file or directory` | cable unplugged, or a different cable (other serial number): `ls -l /dev/serial/by-id/` and pass the right name as `port:=...` |
| `cannot open ...: Operation not permitted` | the container isn't allowed the device: the `c 188:* rmw` rule is missing, or the container wasn't recreated after adding it |
| `cannot open ...: Permission denied` (outside the container) | your user isn't in `dialout`; doesn't apply in the container, which runs as root |
| `/dev/ttyUSB0` appears, then vanishes a second later | Ubuntu's braille-display service `brltty` grabbed the adapter (known with some USB-serial chips); `sudo apt remove brltty` on the host |
| no `(USB low-latency mode on)` in the log | the adapter refused the request: readings still work, with up to 16 ms extra delay on FTDI |
| `no valid data ... checksum errors: 0` | no bytes at all: white/green swapped on TXD/RXD, or no power (red/black) |
| `no valid data ... checksum errors: <rising>` | bytes arrive but don't make frames: wrong `baud_rate`, or the cable's switch on 5 V |
| readings fine, cone not visible in RViz | the frame needs the robot's TF: run with `home`/`view`/`all`; Fixed Frame `root` |

### Why not the header UART

The first plan was the Orin's 40-pin header UART (pins 8 TX / 10 RX = `/dev/ttyTHS1`). On our
Orin (JetPack 7, L4T R39.2.1) its receive pin doesn't work:

- Pin 10 sits at **0.15 V with nothing attached**, and drags the sensor's TX (3.15 V on its
  own) down to **~1.5 V** when connected. That's between a clear 0 and a clear 1, so the
  received bytes come out garbled (mostly `00`, `59` arriving as `49`/`51`/`19`).
- The chip's own settings for the pin are correct: `function=uarta`, input only
  (`tristate=1`), pull-up, input enabled
  (`sudo grep -A 14 uart1_rx /sys/kernel/debug/pinctrl/2430000.pinmux/pinconf-groups`).
  So the problem sits between the chip and the header pin: on NVIDIA's devkit carrier these
  pins pass through a 1.8 V <-> 3.3 V level shifter (the chip runs at 1.8 V, the header at
  3.3 V), and NVIDIA's forums have open reports of the header UART not working on JetPack 7
  (R39.2). No Linux setting fixes it; the suggested route
  (reflashing the pinmux from another computer) is unconfirmed.
- The sensor isn't the problem: it reads perfectly through the USB cable.
- Two smaller findings from the same session: the port's device number on this kernel is
  236 (`ls -l /dev/ttyTHS1` -> `236, 1`), not the 240 other boards show; and I²C bus 7
  (header pins 3/5) already has other devices on it on our board (`0x08`, `0x21`, `0x3b`,
  `0x3c`: something on the carrier or case). Pin 8 idles at 3.3 V, but whether it actually
  transmits was never tested.

If a JetPack update fixes the header: wiring as in the table above but white -> pin 8, green
-> pin 10; add `- 'c 236:* rmw'` (with whatever `ls -l /dev/ttyTHS1` shows) to
`device_cgroup_rules` in `docker-compose.yml`, recreate the container, and launch with
`port:=/dev/ttyTHS1`.

### Later

- **1000 readings/s.** The sensor can do it, but it has to be told (a command, then a
  "save settings" command), and at 115200 baud 1000 frames/s use ~78% of the line, so raise
  the baud rate first. The driver doesn't send commands yet.
- Check the mount against reality: the laser dot, the camera and the TFmini all see the same
  point, which gives the TFmini's real position and aim.

---

## Laser

Quarton VLM-520-03-LPT: a 520 nm green dot module, under 1 mW (Class 2), 7–10 V at ~80 mA, with
its own constant-power driver inside. **Its metal case is connected to + (positive)**: keep it
in the plastic clamp, never touching metal or the frame.

A MOSFET switches it, and an **ESP32 board on USB** drives the MOSFET: the ROS node sends it
`1`/`0` over the USB cable. The ESP32 is there because the Orin's header pins can't drive the
MOSFET (see "Why not an Orin header pin" below).

### Circuit (breadboard)

```
12 V in -> PTC fuse -> 1N5819 (stripe toward the regulator) -> kill switch -> L7809CV IN
L7809CV OUT (9 V) -> laser red          laser black -> IRLB8721 drain (middle leg)
IRLB8721 source (right leg) -> ground   ESP32 D25 -> 100 ohm -> IRLB8721 gate (left leg)
100 kohm from gate to ground            ESP32 GND -> breadboard ground
L7809CV caps: 0.33 uF IN-GND, 0.1 uF OUT-GND, close to its legs
ESP32 micro-USB -> a USB port on the Orin (power and data)
```

- The MOSFET is a switch in the laser's ground lead ("low side"). D25 high (3.3 V) = gate on
  = laser on. The IRLB8721 is fully on at 3.3 V; a 2N7000 may not be.
- The pull-down (gate to ground) keeps the gate off whenever nothing drives D25: while the
  ESP32 boots, while it's being flashed, when it's unplugged. 100 kohm is the design value;
  the 1 Mohm from the pin-32 tests works too.
- The ESP32's GND wire joins its ground to the breadboard's; its USB cable joins it to the
  Orin's. No ground wire from the Orin header: it would be a second path between the same
  grounds (a ground loop).
- Pins on the board (ESP32 module at the top, USB socket at the bottom, as printed): **D25**
  is the 8th pin from the top on the left edge (`EN VP VN D34 D35 D32 D33 D25`); **GND** is
  the 14th on the same edge, between `D13` and `VIN`.
- Why D25: it isn't one of the pins the ESP32 reads at power-up to decide how to boot
  (0, 2, 5, 12, 15), isn't input-only (34–39), and doesn't wiggle during boot (1, 3, 5, 14
  and 15 do).
- With low-side switching, the laser's red lead and case stay at +9 V even while it's off.
- The kill switch cuts the 12 V itself, so it works whatever the software does.
- Servo power stays off this breadboard (amps); only the grounds are shared.
- Commission in this order: regulator alone (9 V at OUT, laser unplugged), then D25 with a
  meter, then the laser with the kill switch off, then the kill switch on, aimed at a wall.

### ESP32 firmware

The board: a 30-pin "ESP32 DevKit" clone (ESP-WROOM-32 module, CP2102 USB chip, micro-USB).
Its program is `firmware/laser_esp32/laser_esp32.ino` at the repo root (an Arduino sketch).
It's flashed from the **Arduino IDE on the laptop** (not from the container, which doesn't
have `firmware/` mounted). What it does:

- Starts with D25 low (laser off).
- Reads single characters at 115200 baud: `1` = on, `0` = off, `?` = report the state.
  Everything else is ignored. It answers in lines: `laser_esp32 ready` (just started),
  `laser_esp32 on`, `laser_esp32 off`, `laser_esp32 off: timeout`.
- **Its own dead-man:** a `1` lasts 200 ms. If the `1`s stop (laser_driver crashed, USB cable
  out, Orin hung), the ESP32 turns the laser off by itself.
- Its blue LED on D2 (on boards that have one) copies D25: a laser indicator that works with
  the kill switch off.

Flashing, with the Arduino IDE (2.x) on the laptop. Once: install **"esp32 by Espressif
Systems"** in its Boards Manager (left bar, board icon; 4.0.0 at the time of writing). Then,
board plugged into the laptop:

1. **File -> Open** `~/pytorch_vision/firmware/laser_esp32/laser_esp32.ino`. The IDE edits the
   repo's own file (it wants a sketch in a folder of the same name, which this is), so
   changes show up in `git status` like any other.
2. **Tools -> Board -> esp32 -> ESP32 Dev Module** (the generic board; fits this one).
3. **Tools -> Port ->** the `/dev/ttyUSB` that appears when the board is plugged in
   (`/dev/ttyUSB0` if it's the only USB-serial device).
4. **Upload** (the -> arrow button, second from the left). It compiles, then flashes: `Connecting...`,
   `Writing at 0x...` up to 100 %, `Hard resetting via RTS pin...`.
5. Check: **Tools -> Serial Monitor**, set to **115200 baud**. Type `?`, Enter ->
   `laser_esp32 off`. Type `1`, Enter -> `laser_esp32 on`, then `laser_esp32 off: timeout`
   200 ms later (and a blink of the blue LED). Close the Serial Monitor afterwards: while it's
   open it holds the port.

Linux only lets members of the `dialout` group open serial ports: if Upload says
`Permission denied`, run `sudo usermod -aG dialout jacob` in a terminal, then log out and
back in.

The port name: `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`
is what most CP2102 boards show (`0001` is the serial number they all report): the laser
driver uses it by default. Check with `ls -l /dev/serial/by-id/` with the board plugged in.
If yours differs, pass it to the launch files (`port:=...` / `laser_port:=...`). The
container may open it because of the `c 188:* rmw` rule (188 = USB-serial devices).

### Software

`laser_driver` (C++ node `laser_node`, node name `laser`), started by `laser.launch.py` and
`all.launch.py`:

- On start it opens the ESP32's port and checks the firmware answers (it sends `0?` and
  waits up to 3 s for a `laser_esp32 ...` line). Something else on that port, or no answer:
  it stops with an error instead of running.
- `/laser/enable` (`std_msgs/Bool`): `true` turns the laser on, `false` off.
- **Dead-man rule:** `true` only lasts `timeout_ms` (200 ms). Whoever wants it on has to keep
  saying so (the tracker: every frame while it has a lock). If that program crashes, hangs,
  or its messages stop (Wi-Fi), the laser goes off by itself within ~220 ms.
- It sends the ESP32 a `1` every 20 ms while the laser should be on (and `0` while not),
  which keeps the ESP32's own 200 ms timer topped up. So a crash of this node, or the USB
  cable coming out, also ends with the laser off.
- `/laser/state` (`std_msgs/Bool`): what the ESP32 reports its pin doing, on every change; a
  subscriber that starts later still gets the latest value.
- On Ctrl+C it sends `0`.

By hand: the slider GUI has a **Laser** checkbox (on while ticked; `pan_tilt_tools`
README). From the command line (Orin, with `all.launch.py` or `laser.launch.py` running):

```bash
ros2 topic pub -r 20 /laser/enable std_msgs/msg/Bool "{data: true}"
```

`ros2 topic pub` publishes a message from the command line; `-r 20` repeats it 20 times a
second, which satisfies the dead-man. The laser stays on while it runs; Ctrl+C and it goes
off within ~0.2 s (the driver logs `no enable=true for 200 ms: laser off`). Watch the state:
`ros2 topic echo /laser/state`.

### Not verified yet

- **The gate while the ESP32 powers up, resets and is flashed**: should stay near 0 V (the
  pin is an input then, and the pull-down wins). Check once with a meter between the gate
  and ground: plug the board in, press its EN button, flash it. Until then, keep the **kill
  switch off** whenever the driver isn't running.
- Turn-on time of the laser module (its internal driver ramps up): matters for the
  blink-on-alternate-frames idea for finding the dot in the camera image.

### Problems

| Symptom | Cause / fix |
|---|---|
| `cannot open /dev/serial/by-id/usb-Silicon_Labs_...: No such file or directory` | board not plugged in; a charge-only USB cable (the board's LED lights but no `ttyUSB` appears: use a data cable); or a board with another name. The message lists what is plugged in: pass the right name as `port:=...` (`laser_port:=...` with `all.launch.py`) |
| `cannot open ...: Operation not permitted` | the container isn't allowed the device: the `c 188:* rmw` rule is missing, or the container wasn't recreated after adding it |
| `no answer from the laser ESP32 ... within 3 s` | firmware not flashed, or that port is another device: see `Received instead:` in the message. Also: a serial monitor (e.g. the Arduino IDE's) still open on the port takes the replies; close it |
| `lost the laser ESP32 ... (Input/output error)` | the USB cable came out (or the board reset hard). The laser is off; plug it back in and start the driver again |
| `the ESP32 switched the laser off by itself` | its 200 ms ran out between two `1`s: USB stalled or the node didn't get CPU time. Once is harmless; often = look at the Orin's load |
| `the ESP32 restarted` | power dip (USB port), its EN button, or a reset over USB. It comes back with the laser off |
| laser flickers off while you publish `true` | messages arriving more than 200 ms apart (Wi-Fi from the laptop); publish on the Orin, raise `-r`, or raise `timeout_ms` |
| Upload: `Permission denied` on the port | your laptop user isn't in `dialout` yet: `sudo usermod -aG dialout jacob`, then log out and in |
| Upload: stuck at `Connecting....`, then fails | hold the board's **BOOT** button until writing starts (some boards' automatic reset is too slow) |
| Upload: port busy | the Serial Monitor (or another program) has the port open: close it |
| compile errors with the esp32 core 4.x | not seen yet (the sketch only uses basic pin and serial calls); if it happens, pick 3.3.13 in the Boards Manager's version box and install that |

### Why not an Orin header pin

The first version drove the gate from Orin header pin 32 (`PG.06`) through the Linux GPIO
device. On our Orin (JetPack 7, L4T R39.2.1) that pin can't drive the MOSFET:

- **Output disabled by default.** All header GPIOs come up as inputs: pin 32's pinmux register
  (`0x02434080`) reads `0x55`, whose bit 4 ("tristate") disconnects the output driver. Linux
  could set the line high all it wanted; the pin stayed at 0 V. Writing `0x45`
  (`sudo busybox devmem 0x02434080 32 0x45`) clears that bit, until the next reboot.
- **Too weak once enabled.** The header pins pass through a 1.8 V <-> 3.3 V level shifter
  (the same parts as in "Why not the header UART"). Pin 32 read ~1.5 V at the gate with the
  100 kohm pull-down, 3.29 V with 1 Mohm, but fell back to ~1.5 V as soon as the laser was
  connected: when the MOSFET starts switching, its drain swing pulls on the gate through the
  MOSFET's internal capacitance, and the pin can't push back.
- **The circuit was fine:** 3.3 V from header pin 1 (a power pin, stiff) on the 100 ohm
  turned the laser on. An ESP32 output pin is just as stiff for this load.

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
