# CSCI_4551_Final_Project

## Run on the lab computer

On an Ubuntu 24.04 computer with ROS 2 Jazzy, colcon, Gazebo and the ROS
packages in `src/*/package.xml` already installed (no Docker, sudo or rosdep
needed), run this from the project root:

```bash
./setup.sh
```

The script checks that the required ROS packages are present, installs placo
and robokin into the project's `.venv`, builds the workspace, and starts Gazebo
with the camera and perception nodes. Once the arm controllers are active and
the overhead camera reports detections, it starts `pick_block.py` to sort the
blocks. Press Ctrl+C to stop the sorter and the simulation. If a required
package is missing, the script names it so the lab administrator can install it.

The first run downloads about 130 MB of Python packages into `.venv`. Later
runs skip that step unless the requirements in `setup.sh` change; delete
`.venv` to force a fresh install.

Options:

- `./setup.sh --color red` sorts only red blocks.
- `./setup.sh --sim-only` starts the simulation without the sorter.
- Any other argument goes to the launch file, e.g. `./setup.sh gui:=false`.

placo needs NumPy 2, but ROS 2 Jazzy's Python message bindings and Ubuntu's
OpenCV are built for NumPy 1, so they cannot run in the same Python. The sorter
therefore runs on the system Python, and starts placo from `.venv` as a helper
process (`src/so101_description/scripts/placo_ik.py`). Do not activate `.venv`
before running ROS nodes.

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

To run the sorter by hand against a simulation started with
`./setup.sh --sim-only`, open a second Bash terminal in the project root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run so101_description pick_block.py
```

Add `--ros-args -p color:=red` to sort only red blocks. Pickup uses the
overhead detections for the block and matching bin, then refines the grasp
with the wrist camera.
