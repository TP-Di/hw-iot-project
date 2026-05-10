[![Review Assignment Due Date](https://classroom.github.com/assets/deadline-readme-button-22041afd0340ce965d47ae6ef1cefeee28c7c493a6346c4f15d667ab976d596c.svg)](https://classroom.github.com/a/aX1jVrpp)

# face_tracker

Autonomous face tracking with ROS2 and Hailo-8L AI accelerator.  
Publisher runs on the **Raspberry Pi 5**, subscriber runs on the **PC**.  
Both must be on the same network with the same `ROS_DOMAIN_ID`.

## Requirements

| Host | OS | ROS2 |
|---|---|---|
| Raspberry Pi 5 | Debian trixie | Jazzy (built for Python 3.13) |
| PC | Ubuntu 24.04 | Jazzy (apt) |

## Run

### 1. Raspberry Pi 5

```bash
~/run_rpi.sh
```

This launches `face_tracker_publisher` — camera capture, Hailo inference, SCRFD decoding, P-controller, and servo driver.

### 2. PC

```bash
~/run_pc.sh
```

This launches `face_tracker_subscriber` — OpenCV window with annotated video and status overlay.

### 3. Manual control (any terminal on the network)

```bash
# Pause tracking
ros2 topic pub --once /face_tracker/enable std_msgs/Bool '{data: false}'

# Resume tracking
ros2 topic pub --once /face_tracker/enable std_msgs/Bool '{data: true}'

# Jog servo manually (pan +10°, tilt 0°)
ros2 topic pub --once /face_tracker/servo_cmd geometry_msgs/Point '{x: 10.0, y: 0.0, z: 0.0}'
```

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/face_tracker/image` | `sensor_msgs/Image` | Pi → PC |
| `/face_tracker/detections` | `face_tracker/FaceDetections` | Pi → PC |
| `/face_tracker/servo_state` | `geometry_msgs/Point` | Pi → PC |
| `/face_tracker/tracking` | `std_msgs/Bool` | Pi → PC |
| `/face_tracker/enable` | `std_msgs/Bool` | PC → Pi |
| `/face_tracker/servo_cmd` | `geometry_msgs/Point` | PC → Pi |

## Parameters

All tunable parameters are in [`config/params.yaml`](config/params.yaml) and can be overridden at launch time without recompilation.

| Parameter | Default | Description |
|---|---|---|
| `frame_width` / `frame_height` | 1280 × 960 | Camera resolution |
| `threshold` | 0.5 | Face detection confidence threshold |
| `nms_threshold` | 0.4 | NMS IoU threshold |
| `kp` | 0.03 | Proportional gain (°/px) |
| `min_delta_deg` | 0.1 | Minimum servo movement to suppress noise |
| `angle_min` / `angle_max` | ±60° | Servo range clamp |
| `pan_dir` / `tilt_dir` | -1 / 1 | Axis orientation (flip if tracking backwards) |
| `model_path` | `/usr/share/hailo-models/scrfd_2.5g_h8l.hef` | Hailo model |

## Hardware (Pi side)

| Component | Detail |
|---|---|
| Camera | Freenove IMX219 via Picamera2 |
| NPU | Hailo-8L, model `scrfd_2.5g_h8l.hef` |
| Pan servo | SG90 on `pwmchip0/pwm1` |
| Tilt servo | SG90 on `pwmchip0/pwm0` |

## Rebuild

**PC:**
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select face_tracker
```

**Pi:**
```bash
cd ~/rclpy_py313_ws
source /opt/ros/jazzy/setup.bash
python3.13 ~/.local/bin/colcon build --packages-select face_tracker \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3.13
```

See [SETUP.md](SETUP.md) for full environment setup details.
