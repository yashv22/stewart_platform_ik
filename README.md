# Stewart Platform IK --- ROS Noetic & Gazebo Simulation

![Stewart Platform Simulation](gif/stewart.gif)

A ROS Noetic + Gazebo 11 simulation of a **6-DOF Stewart Platform
(hexapod)** with six independently actuated prismatic joints.

This repository contains the complete simulation workspace, including
the Stewart platform SDF model, Gazebo joint-control plugin, ROS
packages, launch files, and smooth actuator trajectory testers.

> **Repository:** `stewart_playform_ik`

------------------------------------------------------------------------

## 1. What This Project Does

The project simulates a Stewart platform in Gazebo and provides a ROS
interface for commanding the six actuator positions.

The currently validated control path is:

``` text
trajectory_tester.py / smooth_z.py
              |
              v
   /stewart/position_cmd
              |
              v
    Gazebo joint_controller
              |
              v
      6 prismatic joints
              |
              v
     Stewart platform
```

The actuator-level trajectory system was first validated independently
with smooth movements. Higher-level inverse kinematics can be developed
on top of this working actuator-command interface.

------------------------------------------------------------------------

# 2. Tested Environment

The project was developed around:

-   **Ubuntu 20.04**
-   **ROS 1 Noetic**
-   **Gazebo 11**
-   Python 3
-   C++ / CMake
-   Eigen3

ROS Noetic uses the Gazebo 11 series for its standard ROS/Gazebo
integration. citeturn0search2

> **Important:** ROS Noetic and Gazebo Classic are now end-of-life. For
> reproducibility, use Ubuntu 20.04 + ROS Noetic + Gazebo 11 rather than
> trying to port this project to ROS 2 or a newer Gazebo release.
> Gazebo's official documentation also recommends Gazebo 11 for ROS
> Noetic. citeturn0search0turn0search2

------------------------------------------------------------------------

# 3. Repository Structure

After cloning, the repository should look approximately like this:

``` text
stewart_playform_ik/
│
├── README.md
├── smooth_z.py
├── trajectory_tester.py
│
├── gif/
│   └── stewart.gif
│
└── src/
    │
    ├── stewart/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   │
    │   ├── launch/
    │   │   └── stewart.launch
    │   │
    │   ├── sdf/
    │   │   └── stewart/
    │   │       ├── model.config
    │   │       ├── model.sdf
    │   │       └── model.sdf.erb
    │   │
    │   ├── src/
    │   │   ├── ik.cpp
    │   │   └── ps4_controller.cpp
    │   │
    │   ├── plugin/
    │   │   ├── CMakeLists.txt
    │   │   └── joint_controller.cc
    │   │
    │   └── world/
    │       └── stewart.world
    │
    └── stewart_platform_ik/
        └── stewart_control/
            ├── CMakeLists.txt
            ├── package.xml
            │
            ├── launch/
            │   └── stewart_control.launch
            │
            ├── scripts/
            │   ├── stewart_control.py
            │   ├── stewart_command_publisher.py
            │   ├── stewart_ik.py
            │   └── shaft_control.py
            │
            └── src/
                ├── code.cpp
                ├── IK.h
                └── stewart_control_node.cpp
```

The exact contents may change as the project develops, but the important
point is that **both the `stewart` and `stewart_control` ROS packages
must be inside the workspace `src/` directory.**

------------------------------------------------------------------------

# 4. Install Prerequisites

## 4.1 Ubuntu

Use:

``` text
Ubuntu 20.04 LTS
```

Check your version:

``` bash
lsb_release -a
```

You should see Ubuntu 20.04.

------------------------------------------------------------------------

## 4.2 Install ROS Noetic

If ROS Noetic is not already installed, install ROS Noetic for Ubuntu
20.04 following the official ROS installation procedure.

After installation, make sure ROS is available:

``` bash
source /opt/ros/noetic/setup.bash
```

Check:

``` bash
rosversion -d
```

Expected:

``` text
noetic
```

------------------------------------------------------------------------

# 5. Install Required ROS/Gazebo Packages

Install the packages used by this project:

``` bash
sudo apt update
```

Then:

``` bash
sudo apt install -y \
    build-essential \
    cmake \
    git \
    python3 \
    python3-pip \
    libeigen3-dev \
    gazebo11 \
    libgazebo11-dev \
    ros-noetic-catkin \
    ros-noetic-roscpp \
    ros-noetic-rospy \
    ros-noetic-std-msgs \
    ros-noetic-geometry-msgs \
    ros-noetic-gazebo-msgs \
    ros-noetic-gazebo-ros \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-joy
```

The ROS/Gazebo integration packages for Noetic include `gazebo_ros_pkgs`
and `gazebo_ros_control`; Gazebo's documentation recommends the Gazebo
11 series for ROS Noetic. citeturn0search1turn0search2

Check Gazebo:

``` bash
gazebo --version
```

Expected major version:

``` text
Gazebo multi-robot simulator, version 11.x
```

------------------------------------------------------------------------

# 6. Clone the Repository

Create a workspace:

``` bash
mkdir -p ~/stewart_ws/src
```

Go into the source directory:

``` bash
cd ~/stewart_ws/src
```

Clone the repository:

``` bash
git clone <YOUR_GITHUB_REPOSITORY_URL> stewart_playform_ik
```

For example, the resulting structure should be:

``` text
~/stewart_ws/
└── src/
    └── stewart_playform_ik/
```

### Important

If the repository itself contains the complete workspace with `src/`,
`smooth_z.py`, etc., then use the repository layout described in this
README.

Do **not** create another unnecessary nested `catkin_ws` inside it.

------------------------------------------------------------------------

# 7. Source ROS

Every new terminal that will use ROS should source ROS Noetic:

``` bash
source /opt/ros/noetic/setup.bash
```

Then source this workspace **after building it**:

``` bash
source ~/stewart_ws/devel/setup.bash
```

You can verify that the packages are visible:

``` bash
rospack find stewart
```

and:

``` bash
rospack find stewart_control
```

Both commands should return paths inside `~/stewart_ws/src/`.

------------------------------------------------------------------------

# 8. Install Dependencies Automatically with rosdep

From the workspace:

``` bash
cd ~/stewart_ws
```

Initialize rosdep if necessary:

``` bash
sudo rosdep init
```

If it says that rosdep is already initialized, that is fine.

Then:

``` bash
rosdep update
```

Install dependencies:

``` bash
rosdep install --from-paths src --ignore-src --rosdistro noetic -y
```

This is the preferred way to resolve ROS package dependencies in a
catkin workspace.

------------------------------------------------------------------------

# 9. Build the Workspace

From:

``` bash
cd ~/stewart_ws
```

run:

``` bash
catkin_make
```

Then:

``` bash
source devel/setup.bash
```

Verify:

``` bash
rospack list | grep stewart
```

You should see entries similar to:

``` text
stewart
stewart_control
```

------------------------------------------------------------------------

# 10. IMPORTANT --- Build the Gazebo Joint Controller Plugin

The Stewart model uses a custom Gazebo plugin:

``` text
libjoint_controller.so
```

The plugin source is:

``` text
src/stewart/plugin/joint_controller.cc
```

and its CMake file is:

``` text
src/stewart/plugin/CMakeLists.txt
```

The Gazebo launch file expects the compiled plugin inside:

``` text
src/stewart/plugin/build/
```

### Build it

``` bash
cd ~/stewart_ws/src/stewart/plugin
```

Remove any old CMake cache/build directory if the repository came from
another machine:

``` bash
rm -rf build CMakeCache.txt CMakeFiles
```

Create a fresh build directory:

``` bash
mkdir build
cd build
```

Configure:

``` bash
cmake ..
```

Compile:

``` bash
make -j$(nproc)
```

Verify:

``` bash
ls -lh libjoint_controller.so
```

You should see:

``` text
libjoint_controller.so
```

This step is **required**.

Without this library, Gazebo will load the Stewart model but will not
have the custom ROS-to-Gazebo actuator controller used by the trajectory
scripts.

------------------------------------------------------------------------

# 11. Verify the Gazebo Plugin Path

The launch file automatically adds the plugin directory to Gazebo's
plugin path:

``` xml
<env name="GAZEBO_PLUGIN_PATH"
     value="${GAZEBO_PLUGIN_PATH}:$(find stewart)/plugin/build" />
```

You normally do **not** need to manually export the path.

If you want to verify it after launching:

``` bash
echo $GAZEBO_PLUGIN_PATH
```

The important directory is:

``` text
~/stewart_ws/src/stewart/plugin/build
```

------------------------------------------------------------------------

# 12. Launch the Stewart Platform

First terminal:

``` bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash
```

Then:

``` bash
roslaunch stewart_control stewart_control.launch
```

Gazebo should open and display the Stewart platform.

The launch chain is:

``` text
stewart_control.launch
        |
        └── stewart.launch
              |
              ├── Gazebo
              ├── Stewart world
              ├── Stewart SDF model
              └── Gazebo joint_controller
```

------------------------------------------------------------------------

# 13. Check That ROS Is Running

Open another terminal:

``` bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash
```

Check nodes:

``` bash
rosnode list
```

Check Stewart topics:

``` bash
rostopic list | grep stewart
```

You should see at least:

``` text
/stewart/position_cmd
```

Depending on which components are running, additional Stewart topics may
also appear.

------------------------------------------------------------------------

# 14. Test the Actuator Interface

Check the command topic:

``` bash
rostopic info /stewart/position_cmd
```

Expected type:

``` text
std_msgs/Float32MultiArray
```

The six array values correspond to the six prismatic actuator commands:

``` text
[L1, L2, L3, L4, L5, L6]
```

------------------------------------------------------------------------

# 15. Direct Six-Actuator Test

To test the Gazebo actuator controller directly:

``` bash
rostopic pub -1 /stewart/position_cmd std_msgs/Float32MultiArray \
"{data: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]}"
```

All six actuators should move toward the commanded position.

You can monitor the command:

``` bash
rostopic echo /stewart/position_cmd
```

------------------------------------------------------------------------

# 16. Smooth Trajectory Tester

The repository contains:

``` text
trajectory_tester.py
```

This is the main smooth trajectory testing script.

From the repository/workspace root:

``` bash
cd ~/stewart_ws
```

Make it executable if required:

``` bash
chmod +x trajectory_tester.py
```

Run:

``` bash
python3 trajectory_tester.py
```

The tester provides several smooth actuator trajectories.

## Available Trajectories

### Heave

All six actuators move together:

``` bash
python3 trajectory_tester.py heave
```

Conceptually:

``` text
L1 = L2 = L3 = L4 = L5 = L6
```

------------------------------------------------------------------------

### X Test

``` bash
python3 trajectory_tester.py x
```

This uses a differential actuator pattern intended for testing
X-direction-type motion.

------------------------------------------------------------------------

### Y Test

``` bash
python3 trajectory_tester.py y
```

This uses a differential actuator pattern intended for testing
Y-direction-type motion.

------------------------------------------------------------------------

### Circular Test

``` bash
python3 trajectory_tester.py circle
```

This generates a smooth circular differential actuator pattern.

------------------------------------------------------------------------

### Combined Motion

``` bash
python3 trajectory_tester.py combined
```

This combines:

-   symmetric/heave motion
-   differential X-type motion
-   differential Y-type motion

------------------------------------------------------------------------

### Ramp

``` bash
python3 trajectory_tester.py ramp
```

This smoothly ramps the actuators between approximately:

``` text
0.90 m → 1.10 m → 0.90 m
```

using a smoothstep profile.

------------------------------------------------------------------------

### Individual Actuator Test

``` bash
python3 trajectory_tester.py individual
```

This moves:

``` text
Actuator 1
Actuator 2
Actuator 3
Actuator 4
Actuator 5
Actuator 6
```

one at a time.

This is useful for verifying actuator numbering and identifying physical
actuator correspondence.

------------------------------------------------------------------------

# 17. Simple Smooth Heave Test

There is also:

``` text
smooth_z.py
```

Run:

``` bash
cd ~/stewart_ws
python3 smooth_z.py
```

This provides a simple smooth actuator test with all six actuator
commands changing together.

------------------------------------------------------------------------

# 18. Verify Individual Gazebo Joints

The six prismatic joints are:

``` text
piston1_prismatic_joint
piston2_prismatic_joint
piston3_prismatic_joint
piston4_prismatic_joint
piston5_prismatic_joint
piston6_prismatic_joint
```

Check one:

``` bash
rosservice call /gazebo/get_joint_properties \
"joint_name: 'piston1_prismatic_joint'"
```

Or check all six:

``` bash
for i in 1 2 3 4 5 6; do
    echo "===== PISTON $i ====="
    rosservice call /gazebo/get_joint_properties \
    "joint_name: 'piston${i}_prismatic_joint'"
done
```

You should receive:

``` text
success: True
```

and a joint position/rate.

------------------------------------------------------------------------

# 19. PS4 Controller

The original Gazebo launch file contains an optional `joy` node
configured for:

``` text
/dev/input/js0
```

and a PS4 controller node.

### You do NOT need a PS4 controller

The working trajectory testers:

``` text
smooth_z.py
trajectory_tester.py
```

communicate directly through:

``` text
/stewart/position_cmd
```

Therefore, a physical PS4 controller is **not required** to test the
actuator trajectories.

If you want to use the PS4 controller functionality, connect a
compatible controller and make sure Linux exposes it as a joystick
device.

Check:

``` bash
ls -l /dev/input/js*
```

If no device exists, the trajectory tester can still be used.

------------------------------------------------------------------------

# 20. Troubleshooting

## `Resource not found: stewart`

Check:

``` bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash
```

Then:

``` bash
rospack find stewart
```

If the package is not found, verify that the package is actually inside:

``` text
~/stewart_ws/src/
```

------------------------------------------------------------------------

## `Resource not found: stewart_control`

Check:

``` bash
rospack find stewart_control
```

If it fails, verify that:

``` text
src/stewart_platform_ik/stewart_control/package.xml
```

exists and rebuild:

``` bash
cd ~/stewart_ws
catkin_make
source devel/setup.bash
```

------------------------------------------------------------------------

## `libjoint_controller.so` not found

Check:

``` bash
ls -lh ~/stewart_ws/src/stewart/plugin/build/libjoint_controller.so
```

If it does not exist:

``` bash
cd ~/stewart_ws/src/stewart/plugin
rm -rf build CMakeCache.txt CMakeFiles
mkdir build
cd build
cmake ..
make -j$(nproc)
```

Then relaunch Gazebo.

------------------------------------------------------------------------

## Gazebo says the plugin cannot be loaded

Verify:

``` bash
ls -lh ~/stewart_ws/src/stewart/plugin/build/libjoint_controller.so
```

Then check the model plugin declaration:

``` text
src/stewart/sdf/stewart/model.sdf
```

It should contain:

``` xml
<plugin name="joint_controller" filename="libjoint_controller.so"/>
```

The launch file should add:

``` text
src/stewart/plugin/build
```

to `GAZEBO_PLUGIN_PATH`.

------------------------------------------------------------------------

## `/stewart/position_cmd` has no subscriber

Check:

``` bash
rostopic info /stewart/position_cmd
```

There should be a Gazebo subscriber.

If there is no subscriber:

1.  Stop Gazebo.
2.  Rebuild the plugin.
3.  Verify `libjoint_controller.so`.
4.  Source the workspace.
5.  Relaunch:

``` bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash
roslaunch stewart_control stewart_control.launch
```

------------------------------------------------------------------------

## `catkin_make` fails after moving the repository

This can happen when an old CMake cache contains paths from another
computer/workspace.

Clean the workspace:

``` bash
cd ~/stewart_ws
rm -rf build devel
catkin_make
```

For the Gazebo plugin separately:

``` bash
cd ~/stewart_ws/src/stewart/plugin
rm -rf build CMakeCache.txt CMakeFiles
mkdir build
cd build
cmake ..
make -j$(nproc)
```

------------------------------------------------------------------------

## Gazebo says `Address already in use`

This usually means another Gazebo process is already running.

Check:

``` bash
ps aux | grep gazebo
```

Close the existing Gazebo instance before launching another one.

If necessary:

``` bash
killall gzserver gzclient
```

Then launch again.

------------------------------------------------------------------------

## `rostopic echo /joy` receives nothing

The `/joy` topic requires a joystick device.

Check:

``` bash
ls -l /dev/input/js*
```

If no device exists, this is expected when no joystick/PS4 controller is
connected.

It does **not** prevent the direct trajectory-testing scripts from
working.

------------------------------------------------------------------------

# 21. Important Control Note

The current validated trajectory system operates at the
**actuator-command level**.

For example:

``` text
[1.00, 1.00, 1.00, 1.00, 1.00, 1.00]
```

means that all six prismatic joints receive the same commanded position.

The differential X/Y/circle trajectories in `trajectory_tester.py` are
**test patterns**. They are useful for validating actuator motion and
platform response, but should not automatically be interpreted as a
rigorous Cartesian Stewart-platform inverse-kinematics mapping.

A future geometric IK implementation should calculate the six actuator
lengths from:

``` text
[x, y, z, roll, pitch, yaw]
```

using the actual base-joint and platform-joint geometry defined by the
SDF model.

------------------------------------------------------------------------

# 22. Recommended First Run

For someone cloning this repository for the first time, the shortest
complete procedure is:

### Terminal 1

``` bash
source /opt/ros/noetic/setup.bash

cd ~/stewart_ws

catkin_make

source devel/setup.bash

cd src/stewart/plugin
rm -rf build CMakeCache.txt CMakeFiles
mkdir build
cd build
cmake ..
make -j$(nproc)

cd ~/stewart_ws
source devel/setup.bash

roslaunch stewart_control stewart_control.launch
```

### Terminal 2

``` bash
source /opt/ros/noetic/setup.bash
source ~/stewart_ws/devel/setup.bash

cd ~/stewart_ws

python3 trajectory_tester.py heave
```

If that works, try:

``` bash
python3 trajectory_tester.py combined
```

and:

``` bash
python3 trajectory_tester.py individual
```

------------------------------------------------------------------------

# 23. Project Status

### Working

-   [x] Stewart platform SDF model
-   [x] Gazebo 11 simulation
-   [x] Six prismatic actuator joints
-   [x] Custom Gazebo joint-control plugin
-   [x] ROS actuator command interface
-   [x] Smooth heave trajectory
-   [x] Differential trajectory testing
-   [x] Circular trajectory testing
-   [x] Combined trajectory testing
-   [x] Individual actuator testing
-   [x] Smooth actuator ramp testing
-   [x] Direct ROS topic-based actuator control

### Future Work

-   [ ] Verified geometric inverse kinematics
-   [ ] Full 6-DOF Cartesian trajectory generation
-   [ ] Workspace analysis
-   [ ] Actuator stroke-limit checking
-   [ ] Singularity analysis
-   [ ] Platform pose feedback
-   [ ] Closed-loop control
-   [ ] Controller tuning
-   [ ] Dynamic analysis
-   [ ] Hardware implementation

------------------------------------------------------------------------

# 24. Author

**Yash Verma**

Aerospace Engineering\
Indian Institute of Technology Kanpur

------------------------------------------------------------------------

## License

Add the appropriate license for the repository.
