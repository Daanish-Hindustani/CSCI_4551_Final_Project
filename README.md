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

## Overview

This project was created as a final project for Professor Junaed Sattar's Fall 2026 CSCI 4551 course at the University of Minnesota. We explore creating a robotics arm capable of running in a [Gazebo](https://github.com/gazebosim) simulation using the [ROS2](https://github.com/ros2) framework. Specifically, our robot aims to solve challenges faced on assembly lines with sorting objects by some criteria, in our case sorting blocks by color and placing them into their corresponding colored bins.

## Inverse/Forward Kinematics

Inverse and forward kinematics are handled with [Placo](https://github.com/Rhoban/placo) through the [robokin helpers](https://github.com/legalaspro/robokin/blob/main/src/robokin/placo.py). This greatly simplifies our implementation of FK and IK. Take our `plan_motion` function in `helper_function.py`:
```py
def plan_motion(state, target, stage="arm move"):
    """
    return arm joint angles for a desired tool pose using IK.
    """
    seed = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    q = state.solver.solve_goal(seed, target, n_iters=700)
    error = np.linalg.norm(state.solver.fk(q)[:3, 3] - target[:3, 3])
    if not np.isfinite(q).all() or not np.isfinite(error) or error > 0.01:
        raise RuntimeError(f'{stage}: IK position error {error:.4f} m, limit 0.0100 m')
    return [q[state.solver.joint_names.index(joint)] for joint in ARM]
```
This is all the code we need to write to perform IK - we use a numerical aproach with 700 iterations since Pieper's theorem doesn't apply to our 5-DoF arm. Placo's FK solving is used here to enforce an acceptable positional error of 0.01 meters. With this approach we're able to send the obtained goal joint angles straight to the ROS2 action server, and for picking up blocks we simply move the arm to a fixed height above any detected block. IK/FK is also used to verify reachability, as seen used in the `pick_and_place` function in `pick_block.py`.