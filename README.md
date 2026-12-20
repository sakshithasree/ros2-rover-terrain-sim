<div align="center">

# ROS 2 Rover Terrain Simulation

**A six-wheel skid-steer rover with a 3-DOF robotic arm and two-finger gripper, simulated on rough laterite terrain with dynamic obstacles.**
**Built from scratch with ROS 2 Jazzy, Gazebo Harmonic and ros2_control.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![ros2_control](https://img.shields.io/badge/ros2__control-gz__ros2__control-2ea44f)](https://control.ros.org/)
[![Jetson](https://img.shields.io/badge/NVIDIA-Jetson%20Orin%20Nano-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/embedded/jetson-orin)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

<img src="docs/media/demo.gif" alt="Rover driving over rough terrain, climbing a crater, pushing rocks and picking a hammer with its arm" width="760"/>

</div>

---

## Table of Contents

1. [Overview](#overview)
2. [Key Features](#key-features)
3. [Gallery](#gallery)
4. [Demo Video](#demo-video)
5. [System Architecture](#system-architecture)
6. [Robot Model](#robot-model)
7. [Control Stack](#control-stack)
8. [Simulation World and Physics](#simulation-world-and-physics)
9. [Robotic Arm and Manipulation](#robotic-arm-and-manipulation)
10. [Installation](#installation)
11. [Running the Simulation](#running-the-simulation)
12. [Command Reference](#command-reference)
13. [ROS 2 Interfaces](#ros-2-interfaces)
14. [Headless Deployment on Jetson Orin Nano](#headless-deployment-on-jetson-orin-nano)
15. [Repository Structure](#repository-structure)
16. [Performance Tuning](#performance-tuning)
17. [Troubleshooting](#troubleshooting)
18. [Known Limitations](#known-limitations)
19. [Roadmap](#roadmap)
20. [Contributing](#contributing)
21. [Author](#author)
22. [License](#license)

---

## Overview

This project is a complete simulation of a field rover operating on rough, uneven laterite (red soil) terrain. It covers the full pipeline of a mobile manipulation robot in simulation:

- **Robot description:** the rover and arm are modelled in URDF/xacro, with visual and collision geometry, inertial properties, and joint limits.
- **World:** a heightmap-based terrain with slopes, craters, cones and dynamic rocks, written in SDF.
- **Control:** locomotion and manipulation run through `ros2_control`, using the `gz_ros2_control` hardware interface.
- **Operator tools:** a terminal commander, a real-time keyboard mode, and a game-style controller.
- **Manipulation task:** the rover picks a tool (hammer, screwdriver or ratchet) from a raised table using pre-computed inverse-kinematics poses.

The goal is to provide a realistic, reproducible test bed for rover locomotion and manipulation before deploying to hardware.

---

## Key Features

| Area | Description |
|---|---|
| **Rough terrain world** | Heightmap terrain with slopes, craters and uneven ground, described in SDF |
| **Dynamic obstacles** | Rocks are dynamic rigid bodies with mass, inertia and collision shapes; they are pushed, tilted and rolled by the wheels |
| **Six-wheel skid steer** | Rocker-style legs, six driven wheels, and a differential drive controller mapping velocity commands to wheel speeds |
| **Speed control** | Five-gear speed system from 0.5 m/s to 3.0 m/s, with a manual keyboard driving mode |
| **3-DOF robotic arm** | Shoulder, elbow and wrist revolute joints, plus a two-finger prismatic gripper |
| **Trajectory control** | Arm and gripper driven by `joint_trajectory_controller` instances |
| **Pick and place** | One-command pick from and place on a 40 cm table, using inverse-kinematics grasp poses with clearance checks |
| **Tool models** | SDF models of a claw hammer, flat screwdriver and ratchet, with realistic mass and high-friction grip surfaces |
| **Multiple operator interfaces** | Terminal commander, keyboard manual mode, and a pygame game controller |
| **Edge deployment** | Headless launch scripts for NVIDIA Jetson Orin Nano |

---

## Gallery

| Laterite world | Crater climb |
|---|---|
| ![Laterite world](docs/media/terrain.jpg) | ![Crater climb](docs/media/crater.jpg) |
| **Wheels over dynamic rocks** | **Arm gripping a hammer** |
| ![Rocks](docs/media/rocks.jpg) | ![Arm grip](docs/media/arm_grip.jpg) |

---

## Demo Video

<!-- To embed the video: edit this file on github.com and drag the .mp4 file onto this line. -->

A narrated 1 minute 50 second walkthrough: launch, terrain, skid-steer driving, crater climb, dynamic rocks, suspension close-up, and the arm picking a hammer from a table.

---

## System Architecture

```mermaid
flowchart LR
    subgraph OP[Operator Interfaces]
        CMD[laterite_drive.py<br/>terminal commander]
        GAME[laterite_game.py<br/>game controller]
    end

    subgraph ROS[ROS 2 Jazzy]
        RSP[robot_state_publisher]
        CM[controller_manager]
        JSB[joint_state_broadcaster]
        DD[laterite_drive_controller<br/>diff_drive_controller]
        ARM[laterite_arm_controller<br/>joint_trajectory_controller]
        GRIP[laterite_gripper_controller<br/>joint_trajectory_controller]
        BR[ros_gz_bridge<br/>parameter_bridge]
    end

    subgraph GZ[Gazebo Harmonic]
        WORLD[Laterite terrain world<br/>SDF, dynamic rocks]
        ROVER[Rover and arm model<br/>URDF / xacro]
        GZRC[gz_ros2_control<br/>hardware interface]
    end

    CMD -- "TwistStamped" --> DD
    GAME -- "TwistStamped" --> DD
    CMD -- "JointTrajectory" --> ARM
    CMD -- "JointTrajectory" --> GRIP
    DD --> CM
    ARM --> CM
    GRIP --> CM
    JSB --> CM
    CM <--> GZRC
    GZRC --- ROVER
    ROVER --- WORLD
    BR -- "/clock, IMU" --> ROS
    JSB -- "/joint_states" --> RSP
    RSP -- "/tf, /robot_description" --> ROS
```

**Data flow:**

1. The launch file starts Gazebo with the terrain world, publishes the robot description, and spawns the rover with `ros_gz_sim create`.
2. `gz_ros2_control` loads inside Gazebo and exposes the wheel, arm and gripper joints as command and state interfaces.
3. `controller_manager` activates the drive, arm and gripper controllers.
4. `ros_gz_bridge` bridges the simulation clock and sensor data (IMU) into ROS 2, so every node runs on simulated time.
5. `robot_state_publisher` combines the URDF with `/joint_states` to build the TF tree.
6. The operator nodes send velocity commands to the drive controller and joint trajectories to the arm and gripper controllers.

---

## Robot Model

The rover is described in URDF/xacro and converted to SDF by Gazebo at spawn time.

**Mobility system**
- Rectangular chassis (`base_link`) with rocker-style legs on each side
- Six wheels, all driven, using skid steering (no steering joints)
- Each wheel has visual, collision and inertial definitions, with continuous joints for rotation

**Manipulator**
- Mounted on the chassis at `(0.22, 0.0, 0.086)` m relative to `base_link`
- The CAD model was split into separate links: arm base, upper arm, forearm, wrist, and left and right fingers
- Three revolute joints (shoulder, elbow, wrist) operate in the rover's forward vertical plane
- Two prismatic finger joints form a parallel gripper

**Joint limits**

| Joint | Type | Lower | Upper |
|---|---|---|---|
| `arm_shoulder_joint` | revolute | -1.57 rad | 2.00 rad |
| `arm_elbow_joint` | revolute | -2.40 rad | 2.30 rad |
| `arm_wrist_joint` | revolute | -1.60 rad | 1.60 rad |
| finger joints (x2) | prismatic | 0.000 m | 0.035 m each |

Zero on every arm joint is the exported CAD pose. Positive angles swing the arm forward and down. The gripper opens to roughly 72 mm.

---

## Control Stack

| Controller | Type | Purpose |
|---|---|---|
| `laterite_drive_controller` | `diff_drive_controller/DiffDriveController` | Converts linear and angular velocity commands into left and right wheel velocities (skid steer) |
| `laterite_arm_controller` | `joint_trajectory_controller/JointTrajectoryController` | Interpolated motion of shoulder, elbow and wrist |
| `laterite_gripper_controller` | `joint_trajectory_controller/JointTrajectoryController` | Opens and closes the two prismatic fingers |
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | Publishes joint positions and velocities |

**Skid-steer kinematics.** For a commanded linear velocity *v* and angular velocity *w*, with track width *W*, the left and right side wheel speeds are:

```
v_left  = v - (w * W / 2)
v_right = v + (w * W / 2)
```

All three wheels on each side receive the same command. Turning in place (`w != 0`, `v = 0`) produces the skidding behaviour typical of six-wheel field rovers.

**Speed gears**

| Gear | Speed |
|---|---|
| 1 | 0.5 m/s |
| 2 | 1.0 m/s |
| 3 | 1.5 m/s |
| 4 | 2.2 m/s |
| 5 | 3.0 m/s |

---

## Simulation World and Physics

**World:** `rough_laterite_field_lite.sdf` (default)

- Heightmap terrain textured as red laterite soil
- Slopes, mounds and craters for climbing and descent tests
- Dynamic rocks scattered across the field
- Traffic cones as visual reference markers
- Perimeter walls, trees and surrounding structures

**Physics configuration**

| Parameter | Value | Reason |
|---|---|---|
| Max step size | 0.004 s (4 ms) | Stable wheel-terrain and rock contacts at higher speeds, while keeping the real-time factor acceptable on a laptop |
| Rocks | Dynamic rigid bodies | Each has mass, inertia and a collision shape, so contacts are solved by the physics engine |
| Tools | mu = 2.0 on grip surfaces | Lets the gripper hold tools through friction |

**Why dynamic rocks matter.** Static scenery only tests whether the rover can drive over fixed geometry. Dynamic rocks add a second layer: obstacles move, tilt and roll when the wheels hit them. That is closer to real field conditions, and it exercises the contact solver.

---

## Robotic Arm and Manipulation

### Preset poses

| Pose | Shoulder | Elbow | Wrist | Use |
|---|---|---|---|---|
| `stow` | -0.85 rad | 1.43 rad | 0.00 rad | Folded for driving |
| `ready` | 0.35 rad | 0.75 rad | 0.25 rad | Neutral working pose |
| `pick` | 1.159 rad | 0.140 rad | 0.532 rad | Ground-level reach |
| `carry` | -0.30 rad | 1.20 rad | 0.60 rad | Holding an object while driving |

### Pick from a raised table

The table top is 40 cm above the ground, directly in front of the rover. Grasp poses were computed with inverse kinematics against the real link geometry. Every intermediate pose was checked for clearance against the table.

| Phase | Shoulder | Elbow | Wrist | Gripper height |
|---|---|---|---|---|
| Hover | 30.0 deg | 4.6 deg | 70.3 deg | about 17 cm above the table top |
| Grasp | 36.0 deg | 16.4 deg | 52.5 deg | fingertips about 6 mm above the table top |

A useful rule of thumb: the gripper points straight down when **shoulder + elbow + wrist is roughly 105 degrees**.

**Automatic `pick` sequence:** `ready`, open, hover, lower (half speed), close, lift, `carry`.
**Automatic `place` sequence:** hover, lower, open, lift, `ready`.

### Tool models

| Model | Length | Mass | Collision geometry |
|---|---|---|---|
| Claw hammer | 30 cm | 0.45 kg | Box handle plus box head |
| Flat screwdriver | 22 cm | 0.12 kg | Cylinder grip plus cylinder shaft |
| Ratchet | 20 cm | 0.30 kg | Box handle, cylinder head and socket |
| Table | 34 x 34 cm top, 40 cm high | static | Box top plus box base |

---

## Installation

**Requirements**
- Ubuntu 24.04 LTS
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic

**Dependencies**
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  python3-colcon-common-extensions \
  python3-pygame
```

**Clone and build**
```bash
mkdir -p ~/laterite_rover_ws && cd ~/laterite_rover_ws
git clone https://github.com/sakshithasree/ros2-rover-terrain-sim.git .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Optionally, source the workspace automatically in every new terminal:
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/laterite_rover_ws/install/setup.bash" >> ~/.bashrc
```

---

## Running the Simulation

**Terminal 1: simulation**
```bash
ros2 launch laterite_rover laterite_field.launch.py
```

**Terminal 2: choose an operator interface**
```bash
# Terminal commander (driving, arm, pick and place)
ros2 run laterite_rover laterite_drive.py

# Game-style controller (click the pygame window to give it keyboard focus)
ros2 run laterite_rover laterite_game.py
```

Both interfaces can run at the same time. The commander stays silent while it is idle, so it does not override the game controller.

**Pick a tool from the table:**
```
laterite> spawn table
laterite> spawn hammer
laterite> armspeed 20
laterite> pick
laterite> place
```

Spawn the table only while the rover is at its start position, because it appears at a fixed point in front of the rover.

---

## Command Reference

Commands for the `laterite>` prompt in `laterite_drive.py`.

**Driving**

| Command | Description |
|---|---|
| `forward <m>` | Drive forward a distance in metres |
| `back <m>` | Drive backward a distance in metres |
| `left <deg>` / `right <deg>` | Skid-steer turn in place |
| `uturn` | 180 degree turn in place |
| `manual` | Real-time keyboard driving mode |
| `status` | Show current speed and state |
| `stop` | Stop immediately |

**Arm and gripper**

| Command | Description |
|---|---|
| `arm stow` / `arm ready` / `arm pick` / `arm carry` | Move to a preset pose |
| `arm <shoulder> <elbow> <wrist>` | Move to joint angles in degrees |
| `shoulder up <deg>` / `shoulder down <deg>` | Jog a single joint (also `elbow`, `wrist`) |
| `open` / `close` / `grip <0-100>` | Gripper control |
| `armspeed <deg/s>` | Arm motion speed |
| `joints` | Print current joint angles and the finger gap |

**Manipulation task**

| Command | Description |
|---|---|
| `spawn table` | Place the 40 cm table in front of the rover |
| `spawn hammer` / `spawn screwdriver` / `spawn ratchet` | Place a tool on the table |
| `pick` | Automatic pick from the table |
| `place` | Automatic place on the table |
| `help` | List all commands |

---

## ROS 2 Interfaces

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/laterite_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | in | Velocity command for the skid-steer base |
| `/laterite_drive_controller/odom` | `nav_msgs/msg/Odometry` | out | Wheel odometry |
| `/laterite_arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | in | Arm trajectory command |
| `/laterite_gripper_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | in | Gripper trajectory command |
| `/joint_states` | `sensor_msgs/msg/JointState` | out | All joint positions and velocities |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | out | Transform tree |
| `/robot_description` | `std_msgs/msg/String` | out | URDF |
| `/clock` | `rosgraph_msgs/msg/Clock` | out | Simulation time (bridged from Gazebo) |
| `/laterite_imu` | `sensor_msgs/msg/Imu` | out | IMU (bridged from Gazebo) |

**Example: drive forward at 0.5 m/s from the command line**
```bash
ros2 topic pub -r 10 /laterite_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.5}, angular: {z: 0.0}}}"
```

**Example: inspect the running controllers**
```bash
ros2 control list_controllers
ros2 topic list
ros2 run tf2_tools view_frames
```

---

## Headless Deployment on Jetson Orin Nano

The simulation can run without a GUI on an NVIDIA Jetson Orin Nano, for example over SSH. The Gazebo server runs headless, and the rover is driven with the same terminal commander.

```bash
# On the Jetson, over SSH
cd ~/laterite_rover_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch laterite_rover laterite_field.launch.py
```

Running headless frees the GPU and CPU for physics, which is useful for long test runs and for checking performance on embedded hardware.

---

## Repository Structure

```
.
├── src/
│   └── laterite_rover/          ROS 2 package
│       ├── urdf/                Rover and arm description (xacro)
│       ├── meshes/              Chassis, wheel and arm meshes
│       ├── worlds/              Laterite terrain worlds (SDF)
│       ├── launch/              Launch files
│       ├── config/              ros2_control controller configuration
│       └── scripts/             laterite_drive.py, laterite_game.py
├── tools_sdf/                   Table, hammer, screwdriver and ratchet models
├── docs/media/                  Demo GIF and screenshots
├── README.md
├── CONTRIBUTING.md
└── LICENSE
```

---

## Performance Tuning

| Issue | Recommendation |
|---|---|
| Low real-time factor | Use the default `lite` world, and close other GPU-heavy applications |
| Jittery contacts at speed | Keep the 4 ms physics step; larger steps destabilise wheel-rock contacts |
| Slow on embedded hardware | Run Gazebo headless; reduce the number of dynamic rocks or make some of them static |
| Gripper slipping | Lower `armspeed` during the lift, and make sure the fingers close around the handle, not the tool head |

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Package 'laterite_rover' not found` | Source the workspace in every new terminal: `source ~/laterite_rover_ws/install/setup.bash` |
| Rover does not appear in Gazebo | Run `pkill -9 -f gz`, rebuild with `colcon build --symlink-install`, then relaunch |
| Pasted commands fail with `^[[200~` | Paste with Ctrl+Shift+V, or type the command by hand |
| Game controller does not respond | Click the pygame window so it has keyboard focus |
| `spawn` places the table in the wrong spot | Spawn only while the rover is at its start pose |
| Arm `pick` closes on nothing | Use the manual jog commands and `joints` to fine-tune the grasp, then update the grasp pose |

---

## Known Limitations

- **Rigid arm against a static table.** The arm controllers are much stronger than the rover is heavy. If the grasp pose drives the fingers into the static table, the reaction force can lift the front of the rover. The provided grasp pose stops just above the table surface to avoid this.
- **Fixed spawn positions.** The table and tools spawn at fixed coordinates in front of the rover's start pose. There is no perception yet to locate objects elsewhere.
- **Planar arm.** The arm has no base yaw joint, so lateral alignment with an object is done by turning the rover.
- **Friction-based grasping.** Grasps rely on contact friction. Very fast arm motions can let the tool slip.

---

## Roadmap

- [x] Rough laterite terrain world with dynamic rocks
- [x] Six-wheel skid-steer locomotion with gear-based speed control
- [x] 3-DOF arm with gripper and joint trajectory control
- [x] Pick and place from a raised table
- [x] Terminal, keyboard and game controller interfaces
- [x] Headless deployment on Jetson Orin Nano
- [ ] RGB-D camera and object detection
- [ ] Autonomous pick using perception-based grasp planning
- [ ] Base yaw joint for the arm
- [ ] Nav2 navigation on rough terrain
- [ ] Wheel slip estimation and terrain classification

---

## Contributing

Contributions are welcome: new worlds, sensors, perception, navigation, or improvements to manipulation. Please read [CONTRIBUTING.md](CONTRIBUTING.md), fork the repository, create a feature branch, and open a pull request.

If this project is useful to you, consider giving it a star so others can find it.

---

## Author

**Sakshitha**
Robotics, ROS 2 and simulation
GitHub: [@sakshithasree](https://github.com/sakshithasree)

---

## License

This project is released under the [MIT License](LICENSE). You are free to use, modify and distribute it.
