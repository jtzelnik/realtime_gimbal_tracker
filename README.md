# RealTime Gimbal Tracker

<p align="center">
  <img src="docs/media/tracker_vid_small.gif" width="49%" alt="Pan/tilt gimbal with OAK-D camera on the bench">
  <img src="docs/media/tracker_rviz_small.gif" width="49%" alt="The same gimbal visualized in RViz">
</p>

A pan/tilt gimbal that detects, tracks and points a laser at a moving target, running on a
**Jetson Orin Nano with a PREEMPT_RT kernel and isolated CPU cores**.

**Hardware:** 2× Feetech STS3250 servos · OAK-D S2 (RGB + depth + IMU) · TFmini Plus lidar ·
laser switched by an ESP32 · Jetson Orin Nano (robot), x86 laptop (development + RViz over Ethernet)

**Software:** ROS 2 Jazzy, ros2_control running on isolated core, DepthAI v3 handling stereo image depth processing, fine-tuned YOLO26 running on an Orin Nano-optimized TensorRT engine, all in one Docker image that builds on both x86 and the Orin. Aiming is running on a PID loop at this time (TODO: MPC)

## Pipeline
```
OAK-D RGB + depth ─► perception_node ─► tracker_node ─► aim_node ─► ros2_control ─► servos
                     TensorRT YOLO,      Kalman filter    25 Hz,       core 4, FIFO 50
                     3D detections       per object,      velocity-
                                         target lock      limited
```

## Real-time setup (Orin)
| Layer | Setting |
|---|---|
| Kernel | NVIDIA PREEMPT_RT (`6.8.12-rt-tegra`) |
| Boot line | `isolcpus=managed_irq,domain,4-5 irqaffinity=0-3 kthread_cpus=0-3`: cores 4–5 get no ordinary tasks, IRQs or kernel threads |
| Container | `cap_add: SYS_NICE`, `rtprio: 99`, unlimited `memlock` |
| ros2_control | `cpu_affinity: 4`, `thread_priority: 50` (SCHED_FIFO), `lock_memory: true` |
| Tracker + aim | pinned to core 5 (`taskset -c 5`) |

Worst-case latency on cores 4–5 (`cyclictest`, full CPU + GPU load):

| Kernel | Core 4 | Core 5 |
|---|---|---|
| Stock | 391 µs | 329 µs |
| PREEMPT_RT | 80 µs | 38 µs |
| PREEMPT_RT + isolation | 14 µs | 9 µs |

## Layout
```
Dockerfile, docker-compose.yml, .devcontainer/   the dev image and how it runs
ros2_ws/src/
  pan_tilt_description/   URDF + meshes
  pan_tilt_hardware/      ros2_control plugin for the servos
  pan_tilt_bringup/       all launch files + config
  pan_tilt_perception/    perception, tracker and aim nodes
  pan_tilt_tools/         homing + slider GUI
  tfmini_driver/          lidar driver
  laser_driver/           laser on/off via the ESP32 (200 ms dead-man)
firmware/laser_esp32/     ESP32 sketch
```

## Run
Open the repo in VS Code → **Dev Containers: Reopen in Container**, then:
```bash
cd /app/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch pan_tilt_bringup all.launch.py      # on the Orin (headless)
ros2 launch pan_tilt_bringup monitor.launch.py  # on the laptop: RViz + sliders
```

Details (container setup, camera topics and TF, the Ethernet link, troubleshooting):
[`docs/dev_notes.md`](docs/dev_notes.md) · robot specifics: [`ros2_ws/README.md`](ros2_ws/README.md)
