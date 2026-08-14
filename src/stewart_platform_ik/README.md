# Stewart Platform — Inverse Kinematics Simulation (ROS / Gazebo)
![Stewart platform demo](media/demo.gif)
A 6-DOF Stewart (parallel) platform simulated in **Gazebo** and controlled through **ROS**.
The platform is driven by an inverse-kinematics (IK) node that maps a desired platform
pose to the six actuator (leg) lengths, and executes prescribed roll / pitch / yaw / heave
motions — providing a simulation testbed for moving-platform experiments such as
autonomous drone landing on a moving deck.

> **Scope note:** motion here is *IK-driven and prescribed* (open-loop / feedforward).
> The project provides the platform and its kinematics as a testbed; a closed-loop
> landing controller is a natural extension and is **not** part of this repository.

---

## Overview

A Stewart platform is a parallel manipulator with six prismatic legs connecting a fixed
base to a moving platform, giving full 6-DOF motion (surge, sway, heave, roll, pitch, yaw).
Given a desired platform pose, the **inverse kinematics** problem is to compute the length
each leg must take. This project:

- models the base and platform anchor geometry,
- computes the six leg lengths from a desired pose via a homogeneous transform,
- publishes those commands to a Gazebo model over ROS,
- and sequences prescribed platform motions to emulate deck-like movement.

## Method

For a desired platform pose `(x, y, z, roll, pitch, yaw)`, the homogeneous transformation
`T` from the platform frame to the base frame is constructed. Each leg length is then

```
Lᵢ = ‖ T · pᵢ − bᵢ ‖ − h
```

where `bᵢ` and `pᵢ` are the base-side and platform-side anchor points of leg `i`, and `h`
is the nominal base–platform separation. The resulting six lengths are published as the
actuator commands that drive the platform in Gazebo.

## Repository structure

```
stewart_platform/
├── src/                 # C++ IK node (pose → leg-length computation, ROS pub/sub)
├── stewart_control/     # ROS package: control scripts, launch files, command publishers
├── gif/                 # Demo animations
├── CMakeLists.txt       # Build configuration
├── package.xml          # ROS package manifest
├── LICENSE              # MIT
└── README.md
```

> Confirm the paths above match your tree (e.g. the built executable and launch-file names)
> and adjust before publishing.

## Requirements

- **ROS** (Noetic or Melodic) with a Catkin workspace
- **Gazebo** (the version bundled with your ROS distribution)
- **Eigen3** (linear algebra)
- Standard ROS packages: `roscpp`, `rospy`, `std_msgs`, `geometry_msgs`, `gazebo_msgs`

## Build

Clone into the `src/` directory of a Catkin workspace and build:

```bash
cd ~/catkin_ws/src
git clone https://github.com/yashv22/stewart_platform.git
cd ~/catkin_ws
catkin_make            # or: catkin build
source devel/setup.bash
```

## Run

**1. Spawn the Stewart platform in Gazebo:**

```bash
roslaunch stewart_control stewart.launch
```

**2. Start the IK / control node** (adjust the node name to your executable):

```bash
rosrun stewart_control stewart_control
```

**3. (Optional) publish pose commands** to drive the platform:

```bash
rosrun stewart_control stewart_command_publisher.py
```

If a previous Gazebo instance is still running, clear it first:

```bash
killall -9 gzserver
```

## ROS interface

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/stewart/command_pose`  | `geometry_msgs/Pose`        | in  | Desired platform pose |
| `/stewart/position_cmd`  | `std_msgs/Float32MultiArray`| out | Computed six leg lengths |
| `/gazebo/set_model_state`| service                     | out | Applies platform state in Gazebo |

> Update this table to match the exact topics/services in your code.

## Results

- Working ROS/Gazebo Stewart-platform simulation with a validated inverse-kinematics node.
- Prescribed roll / pitch / yaw / heave motion sequences emulating deck-like platform motion.
- A reusable testbed extensible toward closed-loop, moving-platform drone-landing experiments.

## Possible extensions

- Close the loop: add a landing/tracking controller that reacts to the moving platform.
- Replace scripted motion with recorded or stochastic sea-state deck-motion profiles.
- Add forward kinematics and state feedback for pose verification.

## Author

**Yash Verma** — Dept. of Aerospace Engineering, IIT Kanpur
Project mentor: Dr. Abhishek (SURGE-IITK)

## License

Released under the [MIT License](LICENSE).

## Acknowledgements

If any component (e.g. a Gazebo joint-control plugin or SDF model) was adapted from an
external source, credit it here with a link. Accurate attribution keeps the project's
authorship clear.
