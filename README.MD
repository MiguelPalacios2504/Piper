# Piper ROS 2 (Humble) — fork de control y teleoperación

![ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange.svg)
![humble](https://img.shields.io/badge/ros-humble-blue.svg)

Fork basado en [agilexrobotics/piper_ros](https://github.com/agilexrobotics/piper_ros) (rama `humble`), con:

- Topics Piper separados (`/piper/...`) para no interferir con otros robots
- Paquete `piper_teleop` (gamepad / joints / cartesiano)
- Streaming básico de cámara **Intel RealSense D405**
- Guía de teleoperación **LeRobot líder → Piper seguidor**

Repositorio: [MiguelPalacios2504/Piper](https://github.com/MiguelPalacios2504/Piper)

[English README](README(EN).MD)

---

## Requisitos

| Componente | Versión |
|---|---|
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| Python | ≥ 3.10 |
| `python-can` | > 4.3.1 |
| `piper_sdk` | pip |
| CAN | `can-utils`, `ethtool` |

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
colcon build
source install/setup.bash
```

---

## Topics Piper (importante)

Para evitar choques con `/joint_states` de otros workspaces (p. ej. tesis / LeRobot), el driver usa:

| Topic | Rol |
|---|---|
| `/piper/joint_commands` | Comandos de joint hacia el Piper |
| `/piper/joint_states` | Feedback de joints / pinza del Piper |

El remapeo está en `src/piper/launch/start_single_piper.launch.py`.

---

## 1. Encender el brazo Piper

```bash
cd ~/piper_ros   # o ruta del clone
source install/setup.bash
bash can_activate.sh can0 1000000
ros2 launch piper start_single_piper.launch.py \
  can_port:=can0 auto_enable:=true gripper_exist:=true gripper_val_mutiple:=2
```

Comprobar:

```bash
ros2 topic echo /piper/joint_states --once
```

Debes ver `Enable status:True` en el log del driver.

### MoveIt (brazo real)

Con el driver corriendo en otra terminal:

```bash
source install/setup.bash
export LC_NUMERIC=en_US.UTF-8
ros2 launch piper_with_gripper_moveit demo.launch.py
```

---

## 2. Teleoperación LeRobot → Piper

El bridge vive en el workspace **lerobot** (`lerobot_teleoperation`), no en este repo.
Mapeo de brazo:

| LeRobot | Piper |
|---|---|
| `limb1_to_base_link` | `joint1` |
| `limb2_to_limb1` | `joint2` |
| `limb3_to_limb2` | `joint3` |
| `limb4_to_limb3` | `joint5` |
| `limb5_to_limb4` | `joint6` |
| — | `joint4` fijo en `0.0` |

Pinza (lineal, invertida para coincidir cerrado/abierto):

| LeRobot `limb6` | Piper `gripper` |
|---|---|
| ≈ −1.75 rad (cerrado) | 0.04 m |
| ≈ 0.2 rad (abierto) | 0.0 m |

Config: `lerobot_to_piper_mapping.yaml` en `lerobot_ws`.

### Arranque recomendado (3 terminales)

Cargar en **todas** el entorno FastDDS del teleop (evita cuelgues de CycloneDDS):

```bash
source ~/Documents/GIthub/lerobot_ws/install/setup.bash
source ~/Documents/GIthub/lerobot_ws/install/lerobot_teleoperation/share/lerobot_teleoperation/scripts/teleop_ros_env.bash
```

**Terminal 1 — Piper**

```bash
source ~/piper_ros/install/setup.bash
bash ~/piper_ros/can_activate.sh can0 1000000
ros2 launch piper start_single_piper.launch.py \
  can_port:=can0 auto_enable:=true gripper_exist:=true gripper_val_mutiple:=2
```

**Terminal 2 — LeRobot líder + bridge**

```bash
ros2 launch lerobot_teleoperation lerobot_piper_teleop.launch.py \
  leader_uart_port:=/dev/ttyACM0
```

**Terminal 3 — Verificar**

```bash
ros2 topic echo /leader/joint_states --once
ros2 topic echo /piper/joint_commands --once
ros2 topic info /piper/joint_commands   # Subscription count debe ser 1
```

---

## 3. Cámara RealSense D405

Detectada en este setup: **Intel RealSense D405** (serial típico `218722270179`).

Dependencia:

```bash
pip3 install pyrealsense2
```

Visor color + profundidad (lado a lado):

```bash
cd ~/piper_ros
./scripts/realsense_d405_stream.sh
# o:
python3 scripts/realsense_d405_stream.py --width 640 --height 480 --fps 30
```

Salir con `q` o `ESC`. También puedes usar `realsense-viewer`.

---

## 4. Paquetes útiles de este fork

| Paquete / path | Descripción |
|---|---|
| `src/piper` | Driver CAN / ROS 2 |
| `src/piper_teleop` | Teleop gamepad / joints / cartesiano |
| `src/piper_moveit` | MoveIt 2 |
| `src/piper_sim` | Gazebo / MuJoCo |
| `scripts/realsense_d405_stream.*` | Streaming D405 |
| `Comandos_correr_superbloom` | Notas rápidas de comandos |

---

## Notas URDF / firmware

| Firmware | URDF |
|---|---|
| &lt; S-V1.6-3 | `piper_description_old.urdf` |
| ≥ S-V1.6-3 | `piper_description.urdf` (default) |

Documentación MoveIt: [src/piper_moveit/README.md](src/piper_moveit/README.md)  
Simulación: [src/piper_sim/README.md](src/piper_sim/README.md)

---

## Upstream

Código base y documentación oficial AgileX:

```bash
git remote add upstream https://github.com/agilexrobotics/piper_ros.git
```
