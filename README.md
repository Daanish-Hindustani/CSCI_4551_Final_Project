# CSCI 4551 Final Project

## Run on a lab computer

From the project root on an Ubuntu 24.04 lab computer with ROS 2 Jazzy and
colcon installed, run:

```bash
./run.sh
```

The script installs missing dependencies, builds the workspace, opens Gazebo,
and sorts the blocks. Installing missing system packages may require lab
administrator access. If rosdep cannot install dependencies, the script warns
and attempts the build with the packages already installed. Gazebo stays open
after sorting. Press Ctrl+C to stop it.

To sort only red blocks:

```bash
./run.sh --ros-args -p color:=red
```

## Run individual steps

Run these commands from the project root in Bash.

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

Set up the Python environment for block sorting once:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --only-binary=numpy,scipy,placo,opencv-python-headless \
  'numpy>=2' opencv-python-headless 'placo==0.12.0' \
  'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'
```

## Run the SO-101 simulation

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
source .venv/bin/activate
ros2 run so101_description pick_block.py
```

Add `--ros-args -p color:=red` to sort only red blocks. Pickup uses the
overhead detections for the block and matching bin, then refines the grasp
with the wrist camera.
