# Doob-E Robot

[![license - apache 2.0](https://img.shields.io/:license-Apache%202.0-yellowgreen.svg)](https://opensource.org/licenses/Apache-2.0)
[![License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](https://opensource.org/licenses/BSD-3-Clause)

ROS2 (Humble) package for the **Doob-E** robot system, based on the [Doosan Robotics ROS2](https://github.com/doosan-robotics/doosan-robot2) open-source project.

## Robot Configuration

| Component | Model |
|-----------|-------|
| Robot Arm | Doosan M0609 |
| Gripper | OnRobot RG2 |
| Camera | Intel RealSense D435i |

The D435i camera is mounted on link_6 and is automatically included in Gazebo simulation (`gz:=true`).

## Installation

### Prerequisites

**Docker** is required for the virtual emulator:
[Docker Installation for Ubuntu](https://docs.docker.com/engine/install/ubuntu/)

### Required Dependencies

```bash
sudo apt-get update
sudo apt-get install -y libpoco-dev libyaml-cpp-dev wget \
                        ros-humble-control-msgs ros-humble-realtime-tools ros-humble-xacro \
                        ros-humble-joint-state-publisher-gui ros-humble-ros2-control \
                        ros-humble-ros2-controllers ros-humble-gazebo-msgs ros-humble-moveit-msgs \
                        dbus-x11 ros-humble-moveit-configs-utils ros-humble-moveit-ros-move-group \
                        ros-humble-gazebo-ros-pkgs ros-humble-ros-gz-sim ros-humble-ign-ros2-control
```

### Install Gazebo (Ignition Fortress)

```bash
sudo sh -c 'echo "deb http://packages.osrfoundation.org/gazebo/ubuntu-stable `lsb_release -cs` main" > /etc/apt/sources.list.d/gazebo-stable.list'
wget http://packages.osrfoundation.org/gazebo.key -O - | sudo apt-key add -
sudo apt-get update
sudo apt-get install -y libignition-gazebo6-dev ros-humble-gazebo-ros-pkgs ros-humble-ros-gz-sim ros-humble-ros-gz
```

### Install RealSense ROS2 Driver (for real robot)

```bash
sudo apt-get install -y ros-humble-realsense2-camera
```

### Package Setup

```bash
mkdir -p ~/cobot_ws/src
cd ~/cobot_ws/src
git clone -b humble https://github.com/yevettee/Doob-E.git doosan-robot2
cd ~/cobot_ws/src/doosan-robot2
chmod +x ./install_emulator.sh
sudo ./install_emulator.sh
cd ~/cobot_ws
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build
. install/setup.bash
```

---

## Launch Parameters

| Parameter | Description | Default |
|-----------|-------------|---------|
| `mode` | `real` / `virtual` | `virtual` |
| `name` | Robot namespace | `dsr01` |
| `host` | Controller IP | `127.0.0.1` |
| `port` | Controller port | `12345` |
| `model` | Robot model | `m0609` |
| `color` | `white` / `blue` | `white` |
| `gripper` | `rg2` / `none` | `none` |
| `gz` | Enable Gazebo | `false` |
| `gui` | Enable RViz2 | `false` |

---

## Usage

### RViz2 Visualization

**Virtual mode:**
```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609 color:=white gripper:=rg2
```

**Real robot:**
```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=192.168.137.100 model:=m0609 color:=white gripper:=rg2
```

### Gazebo Simulation

**Virtual mode** (D435i camera included automatically):
```bash
ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py mode:=virtual model:=m0609 color:=white gripper:=rg2
```

**Real robot with Gazebo:**
```bash
ros2 launch dsr_bringup2 dsr_bringup2_gazebo.launch.py mode:=real host:=192.168.137.100 model:=m0609 color:=white gripper:=rg2
```

### MoveIt2

> **Caution:** MoveIt2 requires Controller Version **2.12 or higher**.

**Virtual mode:**
```bash
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py mode:=virtual model:=m0609
```

**Real robot:**
```bash
ros2 launch dsr_bringup2 dsr_bringup2_moveit.launch.py mode:=real model:=m0609 host:=192.168.137.100
```

---

## Credits

Based on [doosan-robotics/doosan-robot2](https://github.com/doosan-robotics/doosan-robot2) (Apache 2.0 / BSD 3-Clause).
