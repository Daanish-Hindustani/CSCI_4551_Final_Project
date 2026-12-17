# CSCI 4551 Final Project

The SO-101 arm sorts colored blocks in Gazebo Harmonic using overhead and wrist cameras.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy installed at `/opt/ros/jazzy`
- Internet access and permission to install system packages with `sudo`
- A desktop session for the Gazebo and RViz windows

## Setup

### System dependencies

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers
sudo apt install ros-jazzy-gz-ros2-control
sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
sudo apt install python3-colcon-common-extensions ros-jazzy-ament-cmake python3-venv
```

### Python dependencies

From the repository root, install the sorter dependencies in a virtual environment.

```bash
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
```

The vision node uses system Python with ROS Jazzy’s `cv_bridge`.

## Build

From the repository root in Bash:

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

This starts Gazebo, perception, and block sorting. Gazebo stays open after
sorting finishes. Press Ctrl+C to stop the launch.

To sort only red blocks:

```bash
ros2 launch so101_description sort.launch.py color:=red
```

Use `gui:=false` to run without the Gazebo window. To launch from another
directory, source the workspace and pass
`sorter_python:=/absolute/path/to/.venv/bin/python`.

## Run the simulation separately

In the first terminal, from the project root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch so101_description sim.launch.py
```

Gazebo opens on the lab desktop. The SO-101 is fixed to the floor, and its ROS
controllers accept position trajectories in radians. Each launch places the
bins and blocks in random slots chosen from 10 predefined bin and 10 block
positions. Add `layout_seed:=<seed>` to repeat a layout, or `randomize_layout:=false` to use the fixed layout in `bench.sdf`.
Press Ctrl+C to stop the simulation. To use the RViz joint slider viewer, launch
`ros2 launch so101_description display.launch.py`.

In a second terminal, source the workspace from the project root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

To check the controllers and move the arm and gripper manually:

```bash
ros2 control list_controllers
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll], points: [{positions: [0.4, -0.3, 0.4, 0.0, 0.0], time_from_start: {sec: 3}}]}}'
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [gripper], points: [{positions: [0.7], time_from_start: {sec: 2}}]}}'
```

The simulated overhead RGB camera publishes images at
`/overhead_camera/image_raw` and calibration information at
`/overhead_camera/camera_info`. It uses 640 × 480 resolution at 15 Hz.
To check that frames are arriving, run:

```bash
ros2 topic hz /overhead_camera/image_raw
```

The wrist-mounted RGB camera moves with the gripper and publishes at
`/wrist_camera/image_raw` and `/wrist_camera/camera_info`, also at 640 × 480
and 15 Hz. Its optical frame is `wrist_camera_optical_frame`. Check its feed with:

```bash
ros2 topic hz /wrist_camera/image_raw
```

The simulation starts `vision_node` automatically. It publishes overhead block
and bin detections on `/vision_node/overhead_objects` and wrist blob measurements
on `/vision_node/wrist_blobs`. The overhead detections include color, object type,
base-frame surface XYZ, and nominal width. Vision finds X/Y in the image and uses
the bench model for object height and width. You can view the annotated feeds on
`/vision_node/debug_image` and `/vision_node/wrist_debug_image`.

With the simulation running, sort blocks by color from the second terminal:

```bash
ros2 run --prefix .venv/bin/python so101_description pick_block.py
```

Add `--ros-args -p color:=red` to sort only red blocks. Pickup uses the
overhead detections for the block and matching bin, then refines the grasp
with the wrist camera.
