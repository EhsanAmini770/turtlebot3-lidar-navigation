# Robot Navigation

Grup 3 developed this ROS 2 simulation for LiDAR-based navigation with a TurtleBot3 Burger. It uses FastSLAM to map the environment, clearance-aware A* to plan routes, and a safety gate to stop the robot when a route is blocked. The Gazebo scenarios cover static obstacles, a narrow aisle, and a moving crate.

The project supervisor is Dr. Öğr. Üyesi EMEL SOYLU <emel.soylu@samsun.edu.tr>.

## Build

Use Ubuntu 22.04 with ROS 2 Humble installed and the ROS apt repository configured. Install the dependencies and build from the repository root.

```bash
sudo apt install git build-essential cmake gazebo libgazebo-dev \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy \
  python3-yaml python3-matplotlib python3-pytest ros-humble-gazebo-ros-pkgs \
  ros-humble-rosbag2 ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description \
  ros-humble-turtlebot3-msgs ros-humble-turtlebot3-teleop ros-humble-rviz2 \
  ros-humble-pybind11-vendor ros-humble-tf2-geometry-msgs

source /opt/ros/humble/setup.bash
# Run sudo rosdep init once if rosdep has not been initialized.
rosdep update --rosdistro humble
cd ros2_ws
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
MAKEFLAGS=-j1 colcon build --executor sequential --symlink-install
```

## Run a delivery depot trial

From the repository root, set up the environment in both terminals.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
```

In the first terminal, start Gazebo and RViz.

```bash
ros2 launch ./experiments/delivery_depot.launch.py scenario:=A
```

In the second terminal, send the goal and write the trial data to a temporary directory.

```bash
python3 experiments/run_world_a.py A 001 --layout depot --output /tmp/depot-trials
```

Use the same scenario in both terminals. The choices are `A` (static detour), `B` (narrow aisle), `C2` (inserted obstacle), and `D_MOVING` (moving crate). Start a fresh simulation and use a new trial ID for each run. Add `gui:=false rviz:=false` to the launch command for a headless run.

## Run tests

From the repository root, source ROS and the built workspace as above, then run the experiment tests and ROS package tests.

```bash
python3 -m pytest experiments/test
cd ros2_ws
colcon test --executor sequential
colcon test-result --verbose
```
