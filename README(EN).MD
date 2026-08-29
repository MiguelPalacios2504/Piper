# Piper ROS 2 (Humble) — control & teleoperation fork

![ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange.svg)
![humble](https://img.shields.io/badge/ros-humble-blue.svg)

Fork based on [agilexrobotics/piper_ros](https://github.com/agilexrobotics/piper_ros) (`humble`), with:

- Namespaced Piper topics (`/piper/...`) to avoid clashes with other robots
- `piper_teleop` package (gamepad / joints / cartesian)
- Basic **Intel RealSense D405** color+depth viewer
- Guide for **LeRobot leader → Piper follower** teleoperation

Repo: [MiguelPalacios2504/Piper](https://github.com/MiguelPalacios2504/Piper)

[README en español](README.MD)

---

## Requirements

Ubuntu 22.04, ROS 2 Humble, Python ≥ 3.10, `python-can` > 4.3.1, `piper_sdk`.

```bash
pip3 install python-can scipy piper_sdk
sudo apt install can-utils ethtool \
  ros-$ROS_DISTRO-ros2-control \
  ros-$ROS_DISTRO-ros2-controllers \
  ros-$ROS_DISTRO-controller-manager
```

```bash
git clone https://github.com/MiguelPalacios2504/Piper.git
cd Piper
colcon build && source install/setup.bash
```

---

## Piper topics

| Topic | Role |
|---|---|
| `/piper/joint_commands` | Joint commands into the driver |
| `/piper/joint_states` | Piper joint / gripper feedback |

Remapping: `src/piper/launch/start_single_piper.launch.py`.

---

## Start the arm

```bash
source install/setup.bash
bash can_activate.sh can0 1000000
ros2 launch piper start_single_piper.launch.py \
  can_port:=can0 auto_enable:=true gripper_exist:=true gripper_val_mutiple:=2
```

MoveIt (real arm, driver already running):

```bash
export LC_NUMERIC=en_US.UTF-8
ros2 launch piper_with_gripper_moveit demo.launch.py
```

---

## LeRobot → Piper teleop

Bridge package: `lerobot_teleoperation` (in the LeRobot workspace).

Arm mapping: limb1→joint1, limb2→joint2, limb3→joint3, limb4→joint5, limb5→joint6; `joint4` fixed at 0.

Gripper (inverted so closed/open match):

| LeRobot `limb6` | Piper `gripper` |
|---|---|
| ≈ −1.75 rad (closed) | 0.04 m |
| ≈ 0.2 rad (open) | 0.0 m |

Use the FastDDS env from `teleop_ros_env.bash`, then:

1. Piper driver (`start_single_piper.launch.py`)
2. `ros2 launch lerobot_teleoperation lerobot_piper_teleop.launch.py leader_uart_port:=/dev/ttyACM0`
3. Check `/piper/joint_commands` has `Subscription count: 1`

---

## RealSense D405

```bash
pip3 install pyrealsense2
./scripts/realsense_d405_stream.sh
```

---

## URDF / firmware

| Firmware | URDF |
|---|---|
| &lt; S-V1.6-3 | `piper_description_old.urdf` |
| ≥ S-V1.6-3 | `piper_description.urdf` (default) |

MoveIt: [src/piper_moveit/README(EN).md](src/piper_moveit/README(EN).md)  
Sim: [src/piper_sim/README(EN).md](src/piper_sim/README(EN).md)

Upstream: `https://github.com/agilexrobotics/piper_ros.git`
