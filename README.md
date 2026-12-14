# CSCI_4551_Final_Project

## Run on the lab computer

On the Ubuntu lab computer, make sure ROS 2 Jazzy, colcon, and an initialized
and up-to-date rosdep are available. From the project root, run:

```bash
./setup.sh
```

The script installs missing project dependencies, prepares the block sorter's
Python environment, builds the workspace, and starts Gazebo with the camera and
perception nodes. Dependency installation may prompt for your sudo password.
Press Ctrl+C to stop the simulation.

To open the RViz joint slider viewer, run
`ros2 launch so101_description display.launch.py` from a sourced workspace.

In a second Bash terminal, source the workspace and check that the controllers
are active. You can also send test trajectories in radians:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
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

With Gazebo running, open a second Bash terminal in the project root to start
sorting blocks:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source .venv/bin/activate
ros2 run so101_description pick_block.py
```

Add `--ros-args -p color:=red` to sort only red blocks. Pickup uses the
overhead detections for the block and matching bin, then refines the grasp
with the wrist camera.
