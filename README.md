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

## The Robot
We use the [SO-101](https://github.com/TheRobotStudio/SO-ARM100), an open-source robotic
arm with 5 revolute joints plus a gripper. The robot is described in
the `so101_description` package. We also added:

- **ros2_control integration** – Gazebo simulates the motors while standard ROS 2 controllers 
command them. The controller manager loads three controllers:
  - `arm_controller` – a `JointTrajectoryController` for the five arm joints
    (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`). It
    accepts goal joint angles through a `FollowJointTrajectory` action server, which is
    where the joint angles from our IK solver are sent.
  - `gripper_controller` – a second `JointTrajectoryController` for the `gripper` joint,
    so that the gripper uses the same action interface as the arm.
  - `joint_state_broadcaster` – publishes the current joint positions and velocities on
    `/joint_states`, which our code reads as the IK seed.

See [`controllers.yaml`](src/so101_description/config/controllers.yaml)
  for the full configuration.

- **Wrist camera** – an RGB camera mounted on the gripper to give a close-up view of blocks
  before grasping. The camera is added to the SO-101 URDF as a fixed link on `gripper_link`, 4 cm 
  forward and 5 cm down, and rotated to look at the fingertips:

```xml
<joint name="wrist_camera_joint" type="fixed">
  <parent link="gripper_link"/>
  <child link="wrist_camera_link"/>
  <origin xyz="0.04 0 -0.05" rpy="0 1.57079632679 0"/>
</joint>
<gazebo reference="wrist_camera_link">
  <sensor name="wrist_camera" type="camera">
    <always_on>true</always_on><update_rate>15</update_rate>
    <topic>/wrist_camera/image_raw</topic>
    <gz_frame_id>wrist_camera_optical_frame</gz_frame_id>
    <camera>
      <horizontal_fov>1.0472</horizontal_fov>
      <image><width>640</width><height>480</height><format>R8G8B8</format></image>
      <clip><near>0.01</near><far>5</far></clip>
    </camera>
  </sensor>
</gazebo>
```

## The Environment
The Gazebo world (`<worlds/sort.sdf>`) is set up like a simple sorting staion.

- **Table** – the arm is fixed to a table that serves as the workspace.
- **Blocks** – small red, green, and blue colored cubes are spawned within a reachable 
  distance of the arm.
- **Bins** – one colored bin per block color, placed at fixed positions near the arm
  and blocks.
- **Overhead camera** – a fixed camera above the table that sees the whole workspace to detect 
  blocks and estimate their positions.

Camera images are bridged from Gazebo to ROS 2 topics with `ros_gz_bridge` and turned
into OpenCV images with `cv_bridge` for the vision pipeline.

`sort.launch.py` brings everything up in one command: it starts Gazebo with the world,
spawns the SO-101 from its URDF, loads the controllers, starts the camera bridges, and
runs the sorting node.

```
ros2 launch so101_description sort.launch.py
```
