# CSCI_4551_Final_Project

## Run on the lab computer

The lab computer needs ROS 2 Jazzy, colcon, Gazebo, the ROS packages listed in
`src/*/package.xml`, and Python venv support with pip already available.
From the project root, run:

```bash
./setup.sh
```

The script installs the sorter's Python packages into the project's `.venv`,
builds the workspace, and starts Gazebo and perception. It starts
`pick_block.py` automatically after the simulated controllers are active.
Press Ctrl+C to stop the simulation.

To open the RViz joint slider viewer, run
`ros2 launch so101_description display.launch.py` from a sourced workspace.

In a second Bash terminal, source the workspace and check that the controllers
are active. For manual test trajectories in radians, launch the simulation by itself
as described below.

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

The sorter uses overhead detections to locate each block and its matching bin,
then refines the grasp with the wrist camera. To run the simulation by itself
for manual controller tests, use `ros2 launch so101_description sim.launch.py`
from a sourced workspace.
