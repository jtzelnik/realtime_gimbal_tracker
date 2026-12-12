# RealTime Gimbal Tracker

<p align="center">
  <img src="docs/media/tracker_vid_small.gif" width="49%" alt="Pan/tilt gimbal with OAK-D camera on the bench">
  <img src="docs/media/tracker_rviz_small.gif" width="49%" alt="The same gimbal visualized in RViz">
</p>
<p align="center">
  <em>Left: the physical gimbal (Feetech servos, OAK-D S2, Jetson Orin Nano). Right: live RViz view of the robot model.</em>
</p>

Working draft. Dev environment + robot code for the pan/tilt laser tracker: a two-axis
Feetech STS3250 gimbal with an OAK-D S2 camera, a TFmini Plus lidar and a laser on it,
eventually tracking the tip of an inverted pendulum. Everything runs in one Docker image that builds
on both the **x86 laptop** and the **Jetson Orin Nano**.

What's in the image:

- NVIDIA's PyTorch container (CUDA, PyTorch, TensorRT tooling), Ubuntu 24.04
- ROS 2 Jazzy + ros2_control, URDF tools, RViz
- DepthAI v3 (the OAK-D library) and its ROS driver, depthai-ros v3
- YOLOv5 + Python extras for the training -> ONNX -> TensorRT side

Status (Dec 2026): servos, homing, slider teleop and the camera (RGB, aligned depth, IMU)
all run together in the container on the laptop, in one connected TF tree. Not yet done:
building on the Orin, the tracker itself.

---

## Repo layout

```
.devcontainer/devcontainer.json   how VS Code opens the container (see "VS Code" below)
Dockerfile                        the image: NVIDIA PyTorch + ROS 2 Jazzy + DepthAI + YOLOv5
docker-compose.yml                how the container runs: GPU, host network, /dev, display
ros2_ws/                          the ROS 2 workspace (robot + camera packages)
  src/pan_tilt_description/         URDF/meshes of the gimbal, incl. camera + TFmini frames
  src/pan_tilt_hardware/            ros2_control plugin talking to the two STS3250 servos
  src/pan_tilt_bringup/             ALL launch files + config: home, sliders, oak, tfmini, laser, all, view
  src/pan_tilt_tools/               Python nodes: homing (startup move to zero) + slider GUI
  src/tfmini_driver/                C++ node reading the TFmini Plus lidar -> /tfmini/range
  src/laser_driver/                 C++ node switching the laser through the ESP32 (/laser/enable)
  README.md                         robot details: calibration, commissioning, frames
firmware/laser_esp32/             ESP32 sketch that switches the laser; flashed from the laptop host
models/                           (not in git) model weights, mounted into the container
```

The robot packages came from the separate `pan_tilt_ros2` repo, which is retired; this
repo is the only copy now. Robot-specific details live in `ros2_ws/README.md`.

---

## How the container is set up (and why)

Things worth knowing because they explain most of the weird stuff:

- **Your folder is mounted, not copied.** `docker-compose.yml` mounts this repo at `/app`
  in the container. Edit a file on the host or in the container, it's the same file.
  (The image also gets a copy at build time via `COPY . .`, but the mount hides it.)
- **Host networking** (`network_mode: host`). The container uses the host's network
  directly, so ROS nodes find each other across containers, the host, and the other
  machine. With the same `ROS_DOMAIN_ID` (0, set in compose), RViz on the laptop can see
  topics published on the Orin.
- **Host IPC** (`ipc: host`). Shares `/dev/shm`, which ROS's default middleware (Fast DDS)
  uses to pass big messages like images between processes.
- **All of `/dev` is mounted**, but the container may only open what
  `device_cgroup_rules` allows: USB devices (189, the OAK), `ttyACM*` (166, the Waveshare
  servo board), `ttyUSB*` (188, USB-serial adapters: the TFmini's FTDI cable and the laser's
  ESP32).
  The numbers are device *major numbers*, the first of the two numbers `ls -l /dev/...`
  prints for a device; one major covers a whole kind of device. Mounting all of `/dev` means devices plugged in *after* the
  container starts still show up, and the container starts fine with nothing plugged in.
- **GUI windows** (RViz, the slider window) draw on your desktop through the X server.
  Compose passes `DISPLAY` and mounts `/tmp/.X11-unix`; `devcontainer.json` runs
  `xhost +si:localuser:root` on the host before starting, which lets root (what the
  container runs as) open windows. That permission resets on logout/reboot, which is why
  VS Code re-runs it every time.
- **One DepthAI, from ROS.** The C++ DepthAI comes from the ROS package
  `ros-jazzy-depthai-v3` (pulled in by the driver `ros-jazzy-depthai-ros-v3`), and the pip
  `depthai` is pinned to the same version at build time. Don't install a second one (e.g.
  building depthai-core from source again): two copies of the same library in one image
  load the wrong one at runtime and crash in confusing ways.
  - Gotcha: in CMake it's **`find_package(depthai_v3 CONFIG REQUIRED)`**, not `depthai`.
    ROS renamed the package so it can sit next to DepthAI v2.
- **GPU**: `runtime: nvidia` in compose. On the laptop that needs the NVIDIA Container
  Toolkit installed on the host.

---

## First-time setup on a machine

On the host (laptop or Orin), with Docker, the NVIDIA Container Toolkit, git and VS Code
(+ the Dev Containers extension) installed:

```bash
git clone https://github.com/jtzelnik/pytorch_vision.git ~/pytorch_vision
```
Downloads the repo. It's private, so the machine needs to be logged in to GitHub first
(`gh auth login`, answer HTTPS + "authenticate Git" = yes).

Then open the folder in VS Code and run **Dev Containers: Reopen in Container**
(Ctrl+Shift+P). The first build takes a while (several minutes: ROS, pip packages);
later builds reuse cached layers and take seconds. Look for these lines in the build log:

- `pinning Python depthai to 3.x.y`
- `ROS Python OK, depthai 3.x.y` (same version) — the image's self-check passed

Then, in a terminal inside the container:

```bash
cd /app/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

- `colcon build` builds all six packages into `build/` and `install/` (logs in `log/`).
- `--symlink-install` makes the installed Python/launch/URDF/YAML files links back to
  `src/`, so editing those takes effect without rebuilding. C++ changes still need
  `colcon build` again.
- `source install/setup.bash` adds the packages to this terminal's ROS environment. New
  terminals do it automatically (the image's `~/.bashrc` sources ROS and the workspace).

**Build per machine.** `build/` and `install/` contain machine code for one CPU type (x86
vs ARM) plus absolute paths. Never copy them between machines; they're git-ignored and
docker-ignored for that reason. Also: only build the workspace **inside the container**,
never natively on the host — same folder, different paths, colcon gets confused.

### Without VS Code

```bash
cd ~/pytorch_vision
docker compose build            # build the image (cached steps show CACHED)
docker compose up -d            # create + start the container in the background
docker compose exec hello_world bash   # open a shell inside it ("hello_world" = service name)
docker compose down             # stop + delete the container (image and files stay)
```
You'll need to run `xhost +si:localuser:root` on the host yourself for GUI windows.

---

## Everyday use

All inside the container. Each `ros2 launch` keeps running in its terminal; Ctrl+C stops
everything it started. Use the **+** in VS Code's terminal panel for more terminals.

Every launch file lives in `pan_tilt_bringup`:

| What | Command | Notes |
|---|---|---|
| **Everything** | `ros2 launch pan_tilt_bringup all.launch.py` | motors + homing + camera + lidar + laser driver, **no windows** (headless: watch and drive from the laptop with `monitor.launch.py`). The usual one. `show_rviz:=true sliders:=true` for RViz and the sliders on this machine (sliders after homing says `READY`); `tfmini:=false` / `laser:=false` to leave those out (use `laser:=false` on the laptop) |
| Motors + homing | `ros2 launch pan_tilt_bringup home.launch.py` | opens `/dev/ttyACM0`, holds the current pose, torque on, then smoothly moves both axes to 0 and reports `READY`. Add `show_rviz:=false` on a headless Orin |
| Slider GUI | `ros2 launch pan_tilt_bringup sliders.launch.py` | needs `home.launch.py` running; start it after `READY` |
| Camera | `ros2 launch pan_tilt_bringup oak.launch.py` | run next to `home` or `view` so the camera frames attach to the robot |
| Laser | `ros2 launch pan_tilt_bringup laser.launch.py` | holds the laser off; on only while something keeps publishing `true` on `/laser/enable` (dead-man, 200 ms), through the ESP32 on USB. Wherever the ESP32 is plugged in (the Orin). Circuit, flashing, safety, test: `ros2_ws/README.md`, "Laser" |
| Lidar | `ros2 launch pan_tilt_bringup tfmini.launch.py` | TFmini through its FTDI USB cable -> `/tfmini/range`, ~100 Hz. Wiring and checks: `ros2_ws/README.md`, "TFmini" |
| Model + fake joint sliders, **no motors** | `ros2 launch pan_tilt_bringup view.launch.py` | safe anytime; for checking the model before powering servos. RViz Fixed Frame = `root` |

Arguments go on the end as `name:=value`, e.g. `ros2 launch pan_tilt_bringup all.launch.py
show_rviz:=true`. `home` and `all` take the hardware ones too (`serial_port`,
`yaw_servo_id`, `pitch_servo_id`, `yaw_direction`, `pitch_direction`); defaults are in
`home.launch.py` and `ros2_ws/README.md`.

`ros2 launch <package> <file>.launch.py` starts a set of nodes from a launch file;
`ros2 run <package> <executable>` starts one program. Mixing them up gives "file not found".

Rules of thumb:
- **One program per device.** Only one process can hold the servo port or the camera.
  If something can't open `/dev/ttyACM0` or find the OAK, something else has it (old
  native ROS on the host, a second launch, a leftover test script).
- **After editing a YAML or launch file**: just restart that launch (symlink-install).
  **After editing C++**: `colcon build`, then restart.
- **After editing Dockerfile / docker-compose.yml / devcontainer.json**: Rebuild Container.

---

## The camera in ROS

`oak.launch.py` starts the DepthAI driver (node name `oak`) with `config/oak.yaml`, plus a
small static transform publisher (`oak_mount_tf`) that attaches the camera to the robot.

Current settings (`oak.yaml`): RGBD pipeline, RGB 640x400 @ 30 fps, depth @ 30 fps aligned
to the RGB camera (subpixel on, extended disparity off), IMU accel 480 Hz / gyro 400 Hz,
accel interpolated onto gyro timestamps, no batching, no neural network.

Topics:

| Topic | What |
|---|---|
| `/oak/rgb/image_raw` | color image |
| `/oak/stereo/image_raw` | depth, `16UC1` = millimetres per pixel, 0 = no depth; same pixel grid as RGB |
| `/oak/rgb/camera_info`, `/oak/stereo/camera_info` | calibration (focal length, center, distortion) |
| `/oak/imu/data` | `sensor_msgs/Imu`, one message per gyro sample (~400 Hz) |

The `/compressed`, `/compressedDepth`, `/theora`, `/zstd` variants are the same images in
other encodings (added automatically by image_transport; they only cost anything if
something subscribes). Use `image_raw` locally; compressed ones are for sending over Wi-Fi.

Handy checks:

```bash
ros2 topic list | grep oak                    # what the driver publishes
ros2 topic hz /oak/stereo/image_raw           # rate (expect ~30)
ros2 topic delay /oak/stereo/image_raw        # capture -> arrival latency (stamp vs now)
ros2 topic echo --once --no-arr /oak/stereo/image_raw   # one message, without the pixel array
ros2 run tf2_ros tf2_echo oak_rgb_optical_frame oak_rgb_camera_optical_frame
```

Measured on the laptop (with `ros2 topic delay`, which is Python, so read these as upper
bounds; a C++ subscriber will be more accurate):

- depth: ~33 ms average, 30–35 ms, std dev ~0.7 ms (very steady)
- IMU: ~11 ms average, 5–22 ms (was ~19 ms before turning batching off)
- for comparison, the old standalone C++ test (camera -> host, 400P, no subpixel/alignment)
  measured ~22–25 ms

### How the camera is attached to the robot (TF)

```
root -> base_link -> yaw_link -> pitch_link -> oak_link -+- oak_rgb_optical_frame   (URDF, CAD)
                                                         +- oak                     (oak_mount_tf)
                                                            +- oak_rgb_camera_frame (driver, factory calibration from here down)
                                                               +- oak_rgb_camera_optical_frame   <- images + depth
                                                               +- oak_imu_frame                  <- IMU
                                                               +- oak_left/right_camera_frame -> ..._optical_frame
```

- The driver publishes everything below `oak` itself, from the camera's calibration.
- The `oak_link -> oak` link is published by `oak_mount_tf` in `oak.launch.py`, not by the
  driver. The driver would only publish it through its own robot_state_publisher, which also
  publishes the camera's URDF on `/robot_description` and would clash with the robot's (the
  controller manager and RViz read that topic). Hence the "Parameter server for
  [oak_state_publisher] is not ready" warning — expected, harmless.
- The offsets (x -0.0375, y -0.0206, z 0.0048 m, yaw -90 deg) come from the URDF's CAD frame
  for the RGB camera; the driver's base frame sits at the RGB camera. `tf2_echo` between the
  CAD frame and the calibrated one gives 0 mm / 0 deg, so the frames are consistent. That
  doesn't prove the CAD matches the real hardware — still to check against a real
  measurement (object at a known spot, see where its depth lands in RViz).

---

## Laptop <-> Orin cable

ROS between the two machines runs over a direct Ethernet cable, not Wi-Fi: Wi-Fi delays
and drops parts of the camera images, and the small messages (joint states, TF) wait behind
them, which is what made RViz on the laptop stutter. Gigabit Ethernet: ~940 Mbit/s, well
under 1 ms, no loss. Wi-Fi stays on for internet and anything else.

| Machine | Interface | Cable address |
|---|---|---|
| laptop | `enp132s0` | `192.168.77.1` |
| Orin | `enP8p1s0` | `192.168.77.2` |

`ros2_ws/fastdds_cable.xml` tells Fast DDS (ROS's middleware) to use only those two
addresses, loopback and shared memory; `docker-compose.yml` loads it
(`FASTRTPS_DEFAULT_PROFILES_FILE`). Without it Fast DDS uses every network it finds and can
send the same data over Wi-Fi as well.

Setup, once per machine, **on the host** (NetworkManager, Ubuntu's network service, keeps
it across reboots):

```bash
# laptop
sudo nmcli connection add type ethernet ifname enp132s0 con-name laptop-orin-cable ipv4.method manual ipv4.addresses 192.168.77.1/24 ipv6.method link-local connection.autoconnect-priority 10
sudo nmcli connection up laptop-orin-cable
# Orin
sudo nmcli connection add type ethernet ifname enP8p1s0 con-name orin-laptop-cable ipv4.method manual ipv4.addresses 192.168.77.2/24 ipv6.method link-local connection.autoconnect-priority 10
sudo nmcli connection up orin-laptop-cable
```

No gateway is set, so internet traffic keeps using Wi-Fi. Check: `ping -c 3 192.168.77.2`
from the laptop. SSH works over it too: `ssh jtzelnik@192.168.77.2`. Undo:
`sudo nmcli connection delete laptop-orin-cable` (laptop) / `orin-laptop-cable` (Orin).

- Each machine alone still works (loopback + shared memory); they just don't see each
  other without the cable.
- Plug the cable in **before** starting ROS: Fast DDS picks its networks when a node
  starts. Plugged in later = restart the launch.
- Back to Wi-Fi: delete the `FASTRTPS_DEFAULT_PROFILES_FILE` line in `docker-compose.yml`
  and recreate the container on both machines.

## VS Code

- `devcontainer.json` sets the workspace to `/app`, installs the Python/C++/CMake
  extensions in the container, runs the `xhost` line on the host, and turns off CMake
  Tools' auto-configure (the "Select a Kit" prompt — we build in the terminal).
- **C++ IntelliSense** (no red squiggles under ROS `#include`s): each C++ package's
  `CMakeLists.txt` has CMake write `build/<package>/compile_commands.json`, the exact
  compiler command for every file, include paths and all, and `devcontainer.json` points
  the C++ extension at those files (`C_Cpp.default.compileCommands`). So: `colcon build`
  once, then the squiggles go. A new C++ package needs the same `set(...)` line in its
  `CMakeLists.txt` and its path added to `devcontainer.json`. Squiggles under a header that
  nothing has compiled yet are normal until the next build.
- **If the container won't start**, the real error is in the Dev Containers log above the
  red `Command failed` line (Ctrl+F `error` in that terminal). Or run
  `docker compose build` / `docker compose up -d` on the host for a cleaner error.
- **Dockerfile gotcha**: VS Code's dev-container tool reads the Dockerfile line by line,
  ignores `\` continuations, and treats *any* line starting with `from` as a `FROM`
  instruction. A Python `from x import y` on its own continuation line broke it once.
  Keep inline Python on one line / use `import x.y`.
- If an editor tab shows a ● (unsaved) and a file changed on disk (e.g. after
  `git apply`), VS Code keeps showing its old copy. Don't save it; use
  **File: Revert File** to reload from disk.

---

## Troubleshooting (things we actually hit)

| Symptom | Cause / fix |
|---|---|
| `Authorization required ... couldn't connect to display ":0"`, RViz `Could not load the Qt platform plugin "xcb"` | X permission. VS Code's `initializeCommand` normally handles it; by hand: `xhost +si:localuser:root` on the host |
| RViz window black / OpenGL errors | `export LIBGL_ALWAYS_SOFTWARE=1` before launching (software rendering, slower but works) |
| `ls -l /dev/ttyACM0` says no such file | board unplugged/unpowered, or it came up as another name: `ls /dev/ttyACM* /dev/ttyUSB*` |
| hardware launch: `Could not open serial port` / servo ID didn't respond | port held by another program, power off, wrong ID |
| `[WARN] Could not enable FIFO RT scheduling policy: Operation not permitted` | the container isn't allowed real-time priority. Fine at 25 Hz. Fix later: `cap_add: [SYS_NICE]` + an `rtprio` ulimit in compose |
| TF: "two or more unconnected trees" between robot and `oak_*` frames | `oak_mount_tf` not running — start the camera with `oak.launch.py`, not the bare driver |
| `colcon build` fails only on the Python packages | newer setuptools vs `--symlink-install`; build without the flag |
| CMake: `Could not find ... "depthai"` | it's `find_package(depthai_v3 ...)` (see above) |
| TFmini: `cannot open /dev/serial/by-id/...: No such file or directory` | cable unplugged, or a different cable: `ls -l /dev/serial/by-id/` on the host and pass the right name as `port:=...` (more in `ros2_ws/README.md`, "TFmini") |
| `CMake Deprecation Warning ... CMake < 3.10` | harmless (fixed in our packages; can still come from others) |
| RViz: `Stereo is NOT SUPPORTED` | about 3D-glasses rendering, not the stereo camera. Harmless |
| driver: `For RVC4 devices we currently support COPY method` | about Luxonis' newer camera platform; the S2 is RVC2. Harmless |
| `ros2 launch <pkg> sliders` -> file not found | launch files need the full name: `ros2 launch pan_tilt_bringup sliders.launch.py` (or `ros2 run pan_tilt_tools sliders`) |
| `all.launch.py`: "Homing did not reach READY ... sliders not started" | homing faulted (reason printed just above). Fix that; the motors still hold their last command |
| old package names (`pan_tilt_startup`, `pan_tilt_teleop`) still work / show up | leftovers in `install/` from before the restructure: `rm -rf build install log` in `/app/ros2_ws`, then `colcon build` |

---

## Git notes

- Never commit `build/`, `install/`, `log/`, `__pycache__/` (ignored already). If build
  output ever gets tracked again: `git rm -r --cached <folder>` untracks it without deleting.
- Edit robot code in `ros2_ws/src` here — the old `pan_tilt_ros2` repo is retired.
- On the Orin: `git pull`, then Rebuild Container if Dockerfile/compose changed, then
  `colcon build` in `/app/ros2_ws`.

---

## To do / open questions

- [ ] Build on the Orin: confirm `ros-jazzy-depthai-ros-v3` installs for arm64, GPU works,
      camera + servos run there
- [ ] Tracker: C++ component (in the same process as the driver for zero-copy images) that
      detects the pendulum tip in RGB+depth, fuses IMU + servo positions, publishes the tip
      position in the robot frame, measures real latency in C++
- [ ] Real-time scheduling in the container (`SYS_NICE`, rtprio) once the control loop gets fast
- [ ] Validate the camera mount against a real measurement (see TF section)
- [ ] Play in the gimbal: compare encoder vs IMU (slow back-and-forth sweep, look for a
      hysteresis loop)
- [ ] IMU sync: try `i_sync_method: COPY` to see what interpolation costs in latency
- [x] TFmini lidar driver (`tfmini_driver`, reads only; see `ros2_ws/README.md`)
- [ ] TFmini at 1000 Hz: raise the sensor's baud rate, then its frame rate (driver needs to
      send commands for that)
- [x] Laser on/off through an ESP32 on USB (the Orin's header pin 32 can't drive the MOSFET:
      `ros2_ws/README.md`, "Why not an Orin header pin")
- [ ] Laser: meter on the gate while the ESP32 powers up, resets (EN button) and is flashed;
      must stay ~0 V. Until then, kill switch off whenever the laser driver isn't up
- [x] Laser checkbox in the slider GUI (publishes `/laser/enable` while ticked), for aiming by hand
- [ ] Orin header UART (pins 8/10): receive pin held low on JetPack 7, so the TFmini uses a
      USB cable for now; recheck after JetPack updates (`ros2_ws/README.md`, "Why not the
      header UART")
- [ ] Pin versions for reproducible builds (ros-apt-source, YOLOv5 commit)
- [ ] Rename the compose service `hello_world` to something meaningful (update
      `devcontainer.json` `"service"` too)
