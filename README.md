# 6-DOF Stewart Platform Simulation in ROS + Gazebo

A **6-DOF Stewart platform simulation and inverse-kinematics testbed** developed using **ROS Noetic, Gazebo, C++, Eigen and Python**.

The project models a six-legged parallel manipulator in Gazebo and provides a ROS-based control pipeline in which a desired platform motion is converted into six actuator commands using geometric inverse kinematics.

The current version also includes a **6-DOF trajectory tester** for commanding heave, translation and rotational motions.

---

## Demo

> Place the project demonstration GIF at:
>
> `src/stewart_platform_ik/media/demo.gif`

![Stewart Platform Demo](gif/stewart.gif)

---

# 1. Project Objective

The objective is to build a working simulation of a Stewart platform capable of responding to commanded:

- X translation
- Y translation
- Z / heave motion
- Roll
- Pitch
- Yaw

The overall control architecture is:

```text
Desired Platform Motion
        |
        v
/stewart/platform_twist
   geometry_msgs/Twist
        |
        v
      IK Node
     ik.cpp
        |
        v
Geometric Inverse Kinematics
        |
        v
Six Actuator Displacements
        |
        v
/stewart/position_cmd
std_msgs/Float32MultiArray
        |
        v
Gazebo Joint Controller
        |
        v
6-DOF Stewart Platform
```

---

# 2. What is a Stewart Platform?

A Stewart platform is a parallel robotic manipulator consisting of:

- A fixed base
- A moving platform
- Six independently actuated legs

By changing the six leg lengths simultaneously, the moving platform can achieve six degrees of freedom.

These are:

| Degree of Freedom | Motion |
|---|---|
| Surge | Translation along X |
| Sway | Translation along Y |
| Heave | Translation along Z |
| Roll | Rotation about X |
| Pitch | Rotation about Y |
| Yaw | Rotation about Z |

The six actuators therefore provide the inputs required to control the complete pose of the platform.

---

# 3. Current Repository Structure

The important source files are organized as follows:

```text
stewart_ws/
│
├── README.md
├── .gitignore
├── trajectory_tester_6dof.py
│
└── src/
    │
    ├── stewart/
    │   │
    │   ├── launch/
    │   │   └── stewart.launch
    │   │
    │   ├── sdf/
    │   │   └── stewart/
    │   │       └── model.sdf
    │   │
    │   ├── world/
    │   │   └── stewart.world
    │   │
    │   ├── plugin/
    │   │   └── joint_controller.cc
    │   │
    │   └── src/
    │       ├── ik.cpp
    │       └── ...
    │
    └── stewart_platform_ik/
        │
        ├── media/
        │   └── demo.gif
        │
        └── stewart_control/
            ├── CMakeLists.txt
            ├── package.xml
            ├── launch/
            ├── scripts/
            ├── include/
            └── src/
```

Generated directories such as `build/`, `devel/` and `install/` should **not** be committed to Git.

---

# 4. Main Components

## 4.1 Gazebo Stewart Model

The physical/simulation geometry is defined in:

```text
src/stewart/sdf/stewart/model.sdf
```

The model contains the Stewart-platform links and joints, including the six prismatic actuator joints:

```text
piston1_prismatic_joint
piston2_prismatic_joint
piston3_prismatic_joint
piston4_prismatic_joint
piston5_prismatic_joint
piston6_prismatic_joint
```

The platform geometry includes:

- Base attachment points
- Platform attachment points
- Six actuator cylinders
- Six actuator shafts
- Ball-joint connections
- Moving platform
- Fixed base

The Gazebo world is:

```text
src/stewart/world/stewart.world
```

---

# 5. Inverse Kinematics

The main inverse-kinematics implementation is:

```text
src/stewart/src/ik.cpp
```

This is the core C++ component responsible for converting the desired platform pose into six actuator displacement commands.

It uses:

```text
C++
ROS
Eigen
```

The IK node is:

```text
/ik
```

---

# 6. Stewart Platform Geometry

The implementation explicitly defines six base attachment points:

```text
B1, B2, B3, B4, B5, B6
```

and six platform attachment points:

```text
P1, P2, P3, P4, P5, P6
```

The platform centre in the neutral configuration is:

```text
(0, 0, 2.125) m
```

The platform attachment points are stored relative to this platform centre.

---

# 7. Pose Representation

The desired platform motion is received as:

```text
geometry_msgs/Twist
```

through:

```text
/stewart/platform_twist
```

The mapping is:

```text
linear.x   -> X translation
linear.y   -> Y translation
linear.z   -> Z / heave

angular.x  -> Roll
angular.y  -> Pitch
angular.z  -> Yaw
```

Therefore, a single ROS `Twist` message represents the commanded 6-DOF platform motion.

---

# 8. Rotation Matrix

The current IK implementation constructs the platform rotation using:

```text
R = Rz(yaw) Ry(pitch) Rx(roll)
```

where:

```text
Rx = rotation about X
Ry = rotation about Y
Rz = rotation about Z
```

The implementation uses Eigen's `AngleAxisd` representation and converts the resulting quaternion expression into an `Eigen::Matrix3d`.

---

# 9. Homogeneous-Transformation Equivalent

For a desired pose, the platform translation is represented as:

```text
T = [x, y, 2.125 + z]
```

For each platform attachment point:

```text
P'i = T + R Pi
```

where:

- `Pi` is the attachment point in the platform frame
- `R` is the desired platform rotation
- `T` is the desired platform translation
- `P'i` is the transformed attachment point in the world frame

This is the geometric transformation used by the IK calculation.

---

# 10. Leg-Length Calculation

For each actuator:

```text
Li = P'i - Bi
```

where:

- `Bi` is the corresponding base attachment point
- `P'i` is the desired platform attachment point

The required geometric leg length is:

```text
|Li| = ||P'i - Bi||
```

This calculation is performed independently for all six legs.

Therefore:

```text
L = [L1 L2 L3 L4 L5 L6]
```

is the required set of six geometric leg lengths for the commanded platform pose.

---

# 11. Neutral Geometric Calibration

The Gazebo model uses a specific neutral configuration.

The neutral platform centre is:

```text
(0, 0, 2.125)
```

The IK code calculates the neutral geometric length of every leg from the actual attachment-point geometry.

For actuator `i`:

```text
Li0 = neutral geometric leg length
```

For a commanded pose:

```text
Li = required geometric leg length
```

The actuator displacement is then:

```text
qi = Li - Li0
```

Thus the output is a displacement relative to the neutral configuration.

This calibration was verified in Gazebo by checking the resulting actuator commands and individual joint states.

---

# 12. Actuator Limits

The actuator geometry in the SDF defines a maximum prismatic travel of approximately:

```text
1.9291 m
```

The IK implementation limits the calculated command to the actuator's modeled range.

The six actuator commands are:

```text
q1
q2
q3
q4
q5
q6
```

and are published together.

---

# 13. ROS Output

The IK publishes:

```text
/stewart/position_cmd
```

with type:

```text
std_msgs/Float32MultiArray
```

The message contains:

```text
data: [q1, q2, q3, q4, q5, q6]
```

For a symmetric heave command, the six values should be approximately equal.

For roll, pitch and yaw, the six values change differentially according to the Stewart-platform geometry.

---

# 14. Gazebo Joint Controller

The Gazebo-side control implementation is located in:

```text
src/stewart/plugin/joint_controller.cc
```

Its role is to provide the Gazebo-side interface between the ROS actuator command topic and the simulated Stewart-platform joints.

The important conceptual separation is:

```text
ik.cpp
   |
   |  Calculates required actuator displacements
   v
/stewart/position_cmd
   |
   v
joint_controller.cc
   |
   |  Applies commands to Gazebo joints
   v
Gazebo Stewart Platform
```

Therefore:

### `ik.cpp`

is responsible for the **kinematics**.

### `joint_controller.cc`

is responsible for the **Gazebo actuator-control interface**.

This separation allows the inverse-kinematics calculation to remain independent of the low-level Gazebo joint actuation mechanism.

---

# 15. Trajectory Tester

The current trajectory-generation script is:

```text
trajectory_tester_6dof.py
```

It is intended for testing the complete 6-DOF control chain.

The trajectory tester publishes:

```text
/stewart/platform_twist
```

using:

```text
geometry_msgs/Twist
```

The tester can therefore command the IK node without directly manipulating individual Gazebo joints.

---

# 16. Six-DOF Motion Testing

The trajectory tester is intended to test:

```text
X
Y
Z / Heave
Roll
Pitch
Yaw
```

This is important because the final actuator commands are not manually selected for each motion.

Instead:

```text
Desired 6-DOF pose
        ↓
IK
        ↓
Six actuator commands
```

The differential actuator motion is therefore generated from the platform geometry.

---

# 17. Example: Heave

For pure heave:

```text
x = 0
y = 0
roll = 0
pitch = 0
yaw = 0
```

and:

```text
z ≠ 0
```

the platform is translated vertically.

Because the platform geometry is symmetric, the six actuator displacements should be approximately equal.

---

# 18. Example: Roll

For a small roll command:

```text
roll ≠ 0
```

while:

```text
x = y = z = pitch = yaw = 0
```

the platform attachment points are rotated about the X-axis.

The six leg lengths therefore become different:

```text
q1 ≠ q2 ≠ ... ≠ q6
```

This differential actuator motion generates the desired platform rotation.

---

# 19. Example: Pitch

For pitch:

```text
pitch ≠ 0
```

the platform rotates about the Y-axis.

Again, the IK determines the six required leg-length changes.

---

# 20. Example: Yaw

For yaw:

```text
yaw ≠ 0
```

the platform rotates about the Z-axis.

The six actuator lengths are recalculated from the rotated platform attachment points.

---

# 21. Direct ROS Testing

After starting Gazebo and the IK node, the system can be tested directly.

### Neutral command

```bash
rostopic pub -r 20 /stewart/platform_twist geometry_msgs/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### Heave

```bash
rostopic pub -r 20 /stewart/platform_twist geometry_msgs/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.02}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### Roll

```bash
rostopic pub -r 20 /stewart/platform_twist geometry_msgs/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.02, y: 0.0, z: 0.0}}"
```

### Pitch

```bash
rostopic pub -r 20 /stewart/platform_twist geometry_msgs/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.02, z: 0.0}}"
```

### Yaw

```bash
rostopic pub -r 20 /stewart/platform_twist geometry_msgs/Twist \
"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.02}}"
```

---

# 22. Monitoring the System

Check running ROS nodes:

```bash
rosnode list
```

The important nodes are:

```text
/gazebo
/gazebo_gui
/ik
/rosout
```

Check the input topic:

```bash
rostopic info /stewart/platform_twist
```

Check the IK output:

```bash
rostopic info /stewart/position_cmd
```

View actuator commands:

```bash
rostopic echo /stewart/position_cmd
```

Check the IK node:

```bash
rosnode info /ik
```

---

# 23. Checking Individual Gazebo Joints

For example:

```bash
rosservice call /gazebo/get_joint_properties \
"joint_name: 'piston1_prismatic_joint'"
```

The same approach can be used for:

```text
piston2_prismatic_joint
piston3_prismatic_joint
piston4_prismatic_joint
piston5_prismatic_joint
piston6_prismatic_joint
```

This is useful for validating that the ROS commands are actually reaching the simulated joints.

---

# 24. Complete Control Pipeline

The complete working system is:

```text
              trajectory_tester_6dof.py
                         |
                         |
                         v
             /stewart/platform_twist
                  geometry_msgs/Twist
                         |
                         v
                  +-------------+
                  |    ik.cpp   |
                  |             |
                  |  6-DOF pose |
                  |      ↓      |
                  |  rotation   |
                  |      ↓      |
                  | leg lengths|
                  |      ↓      |
                  | actuator q  |
                  +-------------+
                         |
                         v
              /stewart/position_cmd
             Float32MultiArray
                         |
                         v
              joint_controller.cc
                         |
                         v
                      Gazebo
                         |
                         v
              Stewart Platform Motion
```

---

# 25. Running the Project From a Fresh Machine

## Step 1 — Install ROS Noetic

Install ROS Noetic and Gazebo on a compatible Ubuntu system.

## Step 2 — Create the workspace

```bash
mkdir -p ~/stewart_ws/src
cd ~/stewart_ws/src
```

## Step 3 — Clone

```bash
git clone https://github.com/yashv22/stewart_platform_ik.git
```

## Step 4 — Source ROS

```bash
source /opt/ros/noetic/setup.bash
```

## Step 5 — Install dependencies

```bash
sudo apt update

sudo apt install \
ros-noetic-roscpp \
ros-noetic-rospy \
ros-noetic-std-msgs \
ros-noetic-geometry-msgs \
ros-noetic-gazebo-ros \
ros-noetic-gazebo-msgs \
libeigen3-dev
```

## Step 6 — Build

```bash
cd ~/stewart_ws
catkin_make
```

## Step 7 — Source the workspace

```bash
source ~/stewart_ws/devel/setup.bash
```

## Step 8 — Launch Gazebo

```bash
roslaunch stewart stewart.launch
```

## Step 9 — Start IK

In another terminal:

```bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash

rosrun stewart ik
```

## Step 10 — Start a trajectory test

In another terminal:

```bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash

python3 ~/stewart_ws/trajectory_tester_6dof.py
```

Use the trajectory options implemented by the script.

---

# 26. Troubleshooting

## Gazebo says the server is already running

Check:

```bash
ps aux | grep gazebo
```

and:

```bash
rosnode list
```

An existing Gazebo process can cause:

```text
Unable to start server
Address already in use
```

Terminate the old simulation before launching another one.

---

## `/ik` is missing

Check:

```bash
rosnode list
```

Then start:

```bash
rosrun stewart ik
```

If the executable is missing, rebuild:

```bash
cd ~/stewart_ws
catkin_make
source devel/setup.bash
```

---

## `/stewart/position_cmd` has no publisher

Check:

```bash
rostopic info /stewart/position_cmd
```

The expected publisher is:

```text
/ik
```

Also check:

```bash
rosnode info /ik
```

The IK node should subscribe to:

```text
/stewart/platform_twist
```

and publish:

```text
/stewart/position_cmd
```

---

## Multiple movement commands cause unexpected motion

Only run **one active trajectory/command publisher at a time**.

For example, do not simultaneously run two separate:

```bash
rostopic pub -r ...
```

commands on:

```text
/stewart/platform_twist
```

because both publishers will send commands to the IK node and can produce apparently oscillatory or conflicting actuator commands.

---

# 27. Current Validation

The current implementation has been tested for:

```text
✓ Gazebo Stewart-platform model
✓ ROS-Gazebo communication
✓ Six prismatic actuators
✓ Geometric inverse kinematics
✓ Neutral geometric calibration
✓ Six actuator command generation
✓ Heave
✓ Roll
✓ Pitch
✓ Yaw
✓ X/Y motion testing
✓ Combined motion testing
✓ Individual actuator testing
✓ ROS topic verification
✓ Gazebo joint-state verification
```

The geometric IK has been verified by commanding small platform motions and observing the corresponding six actuator outputs.


# 28. Future Drone-Landing Application

The Stewart platform can also serve as a controllable moving-deck simulation environment.

A future drone-landing architecture can be:

```text
Desired Deck Motion
        |
        v
Stewart Platform
        |
        v
Moving Landing Surface
        |
        v
Drone Dynamics / Controller
        |
        v
Landing Experiment
```

The present project therefore provides the **Stewart-platform simulation and kinematic foundation** for such future experiments.

---

# 29. Limitations of the Current Version

The current project is primarily a **geometric inverse-kinematics and Gazebo control simulation**.

It does not yet include:

- Closed-loop ball balancing
- Camera-based ball detection
- PID ball-position controller
- LQR controller
- Full Stewart-platform inverse dynamics
- Actuator force/torque control
- Real actuator hardware
- Actual drone landing control

These are extensions of the current simulation rather than components of the present implementation.

---

# 30. Project Status

```text
[✓] 6-DOF Stewart platform model
[✓] Gazebo simulation
[✓] ROS Noetic integration
[✓] Six prismatic actuators
[✓] Geometric inverse kinematics
[✓] Neutral geometric calibration
[✓] Six actuator command generation
[✓] Heave motion
[✓] Roll motion
[✓] Pitch motion
[✓] Yaw motion
[✓] X/Y testing
[✓] Combined motion testing
[✓] Individual actuator testing
[✓] 6-DOF trajectory testing
[ ] Vision feedback
[ ] Dynamic stabilization
[ ] Drone landing experiment
[ ] Hardware implementation
```

---

# Author

**Yash Verma**  
Aerospace Engineering  
Indian Institute of Technology Kanpur

GitHub:  
https://github.com/yashv22/stewart_platform_ik
