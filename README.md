<div align="center">

# 🚀 ROS 2 Rover Terrain Simulation

**A six-wheel rover with a robotic arm, simulated on rough laterite terrain: built from scratch in ROS 2 Jazzy & Gazebo Harmonic.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![ros2_control](https://img.shields.io/badge/ros2__control-enabled-2ea44f)](https://control.ros.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

<img src="docs/media/demo.gif" alt="Rover driving over rough terrain and picking a hammer with its arm" width="720"/>

⭐ **If you find this useful, give it a star, and feel free to fork it and build on it!**

</div>

---

## ✨ Highlights

| | |
|---|---|
| 🌋 **Rough laterite world** | Heightmap terrain with slopes, craters and scattered rocks, all described in SDF |
| 🪨 **Dynamic rocks** | Rocks have real mass, inertia and collision, so the wheels push, tilt and roll them |
| 🛞 **Six-wheel skid steer** | Rocker suspension keeps all six wheels in contact; differential drive controller via `ros2_control` |
| 🦾 **Robotic arm** | Shoulder, elbow, wrist and two-finger gripper, driven by joint trajectory controllers |
| 🔨 **Pick from a table** | Simulated hammer, screwdriver and ratchet models; inverse-kinematics grasp poses |
| 🎮 **Three ways to drive** | Terminal commander, keyboard manual mode, and a game-style controller |
| 🧠 **Edge-ready** | Runs headless on a Jetson Orin Nano |

## 📸 Gallery

| Laterite world | Crater climb |
|---|---|
| ![Laterite world](docs/media/terrain.jpg) | ![Crater climb](docs/media/crater.jpg) |
| **Wheels over dynamic rocks** | **Arm gripping a hammer** |
| ![Rocks](docs/media/rocks.jpg) | ![Arm grip](docs/media/arm_grip.jpg) |

## 🎬 Demo video

<!-- On github.com: edit this README, drag your video file here, and GitHub will embed it. -->
Full narrated demo (1:50): rover launch → terrain → crater climb → rocks → suspension → arm pick.

## 🧩 Architecture

```mermaid
flowchart LR
    subgraph User
        CMD[laterite_drive.py<br/>terminal commander]
        GAME[laterite_game.py<br/>game controller]
    end
    subgraph ROS2[ROS 2 Jazzy]
        RSP[robot_state_publisher]
        CM[controller_manager<br/>ros2_control]
        DD[diff drive controller]
        ARM[arm trajectory controller]
        GRIP[gripper trajectory controller]
        BR[ros_gz_bridge]
    end
    subgraph GZ[Gazebo Harmonic]
        WORLD[laterite terrain world<br/>SDF + dynamic rocks]
        ROVER[rover + arm model<br/>URDF / xacro]
        GZRC[gz_ros2_control plugin]
    end
    CMD -- cmd_vel --> DD
    GAME -- cmd_vel --> DD
    CMD -- joint trajectories --> ARM
    CMD -- joint trajectories --> GRIP
    DD --> CM
    ARM --> CM
    GRIP --> CM
    CM <--> GZRC
    GZRC --- ROVER
    ROVER --- WORLD
    BR -- /clock, IMU --> ROS2
    RSP -- TF tree --> ROS2
```

## 🚀 Quick start

**Requirements:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic

```bash
# 1. Install dependencies
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
                 ros-jazzy-ros2-controllers ros-jazzy-xacro python3-pygame

# 2. Clone and build
mkdir -p ~/laterite_rover_ws && cd ~/laterite_rover_ws
git clone https://github.com/sakshithasree/ros2-rover-terrain-sim.git .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 3. Launch the simulation
ros2 launch laterite_rover laterite_field.launch.py
```

In a **second terminal**:
```bash
cd ~/laterite_rover_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run laterite_rover laterite_drive.py     # terminal commander
# or
ros2 run laterite_rover laterite_game.py      # game-style controller
```

## 🕹️ Commander cheat sheet

At the `laterite>` prompt:

| Command | What it does |
|---|---|
| `forward 2` / `back 1` | Drive a distance in metres |
| `left 90` / `right 45` / `uturn` | Skid-steer turns in place |
| `manual` | Keyboard driving mode |
| `arm ready` / `arm stow` / `arm carry` | Arm preset poses |
| `arm 30 4.6 70.3` | Set shoulder, elbow, wrist angles (degrees) |
| `open` / `close` | Gripper |
| `spawn table` · `spawn hammer` | Add the table and a tool in front of the rover |
| `pick` / `place` | Automatic pick from / place on the table |
| `help` | List all commands |

## 📁 Repository layout

```
.
├── src/laterite_rover/     # ROS 2 package: URDF/xacro, worlds, launch, configs, scripts
├── tools_sdf/              # SDF models: table, hammer, screwdriver, ratchet
└── docs/media/             # GIF and screenshots used in this README
```

## 🛣️ Roadmap

- [x] Rough laterite terrain with dynamic rocks
- [x] Six-wheel skid-steer drive with rocker suspension
- [x] Robotic arm with gripper and pick-from-table
- [ ] Camera + depth perception
- [ ] Autonomous object detection and pick
- [ ] Nav2 navigation on rough terrain

## 🤝 Contributing

Contributions, ideas and bug reports are welcome! See [CONTRIBUTING.md](CONTRIBUTING.md).
Fork the repo, create a branch, and open a pull request.

## 👩‍💻 Author

**Sakshitha**: robotics & ROS 2 simulation
[GitHub @sakshithasree](https://github.com/sakshithasree)

## 📄 License

Released under the [MIT License](LICENSE): free to use, modify and share.
