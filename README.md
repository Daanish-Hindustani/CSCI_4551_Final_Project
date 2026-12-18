# CSCI 4551 Final Project

The SO-101 arm sorts colored blocks in Gazebo using overhead and wrist cameras.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy (ROS Base or Desktop) already installed at `/opt/ros/jazzy`
- Internet access and permission to install system packages with `sudo`

## Setup

### System dependencies

With Jazzy Base or Desktop installed, run:
```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers
sudo apt install ros-jazzy-gz-ros2-control
sudo apt install python3-colcon-common-extensions python3-venv
sudo apt install ros-jazzy-cv-bridge
```

### Python dependencies
```bash
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
```

## Build
From the repository root:
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Run

From the repository root in Bash:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch so101_description sort.launch.py
```
