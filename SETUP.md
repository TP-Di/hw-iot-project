# face_tracker ROS2 Setup

Two nodes: **publisher** runs on the Raspberry Pi 5, **subscriber** runs on the PC.
Both must be on the same network with the same `ROS_DOMAIN_ID`.

---

## Raspberry Pi 5 (Debian trixie)

### Environment

ROS2 Jazzy C libraries are installed from the Ubuntu Noble apt repo with pinning.
`rclpy`, `cv_bridge`, and `face_tracker` are built from source for **Python 3.13**
(the system Python that owns the libcamera and Hailo hardware drivers).

Workspace: `~/rclpy_py313_ws/`

`~/.bashrc` already sources everything:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rclpy_py313_ws/install/setup.bash
export PATH=/opt/ros/jazzy/bin:~/.local/bin:$PATH
export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=42
```

### Run

```bash
~/run_rpi.sh
# or with a custom domain ID:
~/run_rpi.sh 42
```

`run_rpi.sh` contents:

```bash
#!/bin/bash
export ROS_DOMAIN_ID=${1:-${ROS_DOMAIN_ID:-42}}
source /opt/ros/jazzy/setup.bash
source ~/rclpy_py313_ws/install/setup.bash
export PATH=/opt/ros/jazzy/bin:~/.local/bin:$PATH
export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:$LD_LIBRARY_PATH
python3.13 /opt/ros/jazzy/bin/ros2 launch face_tracker rpi.launch.py
```

### Rebuild (after editing source)

```bash
source /opt/ros/jazzy/setup.bash
source ~/rclpy_py313_ws/install/setup.bash
export PATH=/opt/ros/jazzy/bin:~/.local/bin:$PATH
export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:$LD_LIBRARY_PATH

cd ~/rclpy_py313_ws
python3.13 ~/.local/bin/colcon build \
  --packages-select face_tracker \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3.13

# Fix shebang after rebuild
sed -i '1s|#!/usr/bin/env python3.*|#!/usr/bin/env python3.13|' \
  install/face_tracker/lib/face_tracker/publisher.py \
  install/face_tracker/lib/face_tracker/subscriber.py
```

---

## PC (Ubuntu 24.04, ROS2 Jazzy via apt)

### Environment

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
```

Add to `~/.bashrc` if not already there.

### Run

```bash
~/run_pc.sh
# or with a custom domain ID:
~/run_pc.sh 42
```

`run_pc.sh` contents:

```bash
#!/bin/bash
export ROS_DOMAIN_ID=${1:-${ROS_DOMAIN_ID:-42}}
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch face_tracker pc.launch.py
```

### Rebuild (after editing source)

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select face_tracker
```

---

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/face_tracker/image` | `sensor_msgs/Image` | Pi → PC |
| `/face_tracker/detections` | `face_tracker/FaceDetections` | Pi → PC |
| `/face_tracker/servo_state` | `geometry_msgs/Point` | Pi → PC |
| `/face_tracker/tracking` | `std_msgs/Bool` | Pi → PC |
| `/face_tracker/enable` | `std_msgs/Bool` | PC → Pi |
| `/face_tracker/servo_cmd` | `geometry_msgs/Point` | PC → Pi |

Manual control from any terminal on the network:

```bash
# Pause tracking
ros2 topic pub --once /face_tracker/enable std_msgs/Bool '{data: false}'

# Resume tracking
ros2 topic pub --once /face_tracker/enable std_msgs/Bool '{data: true}'

# Move servo manually (pan +10°, tilt 0°)
ros2 topic pub --once /face_tracker/servo_cmd geometry_msgs/Point '{x: 10.0, y: 0.0, z: 0.0}'
```

---

## Hardware (Pi side)

| Component | Detail |
|---|---|
| Camera | Freenove IMX219, via Picamera2 |
| NPU | Hailo-8L, model `scrfd_2.5g_h8l.hef` |
| Pan servo | SG90 on PWM `pwmchip0/pwm1` |
| Tilt servo | SG90 on PWM `pwmchip0/pwm0` |
| Servo range | ±60° hard limit |

---

## Why Python 3.13 on the Pi

ROS2 Jazzy apt packages are built for Python 3.12 (Ubuntu Noble). Debian trixie ships
Python 3.13, and the libcamera and Hailo hardware drivers are compiled as
`.cpython-313` extension modules — ABI-incompatible with Python 3.12.

The fix was to build `rclpy`, `cv_bridge`, and `face_tracker` from source in
`~/rclpy_py313_ws/` targeting Python 3.13, so all hardware and ROS2 code live in
the same interpreter.

Key built artefacts:

- `~/rclpy_py313_ws/` — colcon workspace (rclpy, cv_bridge, face_tracker)
- `/usr/lib/aarch64-linux-gnu/libboost_python313.so.1.83.0` — built from Boost 1.83 source
- `/usr/lib/aarch64-linux-gnu/cmake/boost_python-1.83.0/libboost_python-variant-*-py3.13.cmake` — cmake config for cv_bridge build
