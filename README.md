# CSCI_4551_Final_Project

Csci 4551 final project

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y   # installs cv_bridge, OpenCV, etc. from package.xml
colcon build --symlink-install
source install/setup.bash
ros2 launch so101_description display.launch.py
```

## Run the SO-101 in Gazebo on your Mac(WILL BE REMOVED PRIOR TO SUBMISSION) - MAC ONLY

Open Docker Desktop and run these commands from the project root:

```bash
docker build -t so101-jazzy .
docker run --rm --init -d --name so101-jazzy -p 127.0.0.1:6080:6080 so101-jazzy
```

If an older `so101-jazzy` container is already running, stop it with
`docker stop so101-jazzy` before starting the new one.

Open [Gazebo in your browser](http://localhost:6080/vnc.html?autoconnect=true).
The SO-101 is fixed to the floor. Gazebo simulates the joints, and the ROS
controllers accept position trajectories in radians.

In a second Mac terminal:

```bash
docker exec -it so101-jazzy bash
source /workspace/install/setup.bash
ros2 control list_controllers
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll], points: [{positions: [0.4, -0.3, 0.4, 0.0, 0.0], time_from_start: {sec: 3}}]}}'
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [gripper], points: [{positions: [0.7], time_from_start: {sec: 2}}]}}'
```

Stop the container with `docker stop so101-jazzy`. To use the RViz slider
viewer, run the same container command with
`bash /usr/local/bin/start-desktop display.launch.py` after the image name.

The simulated overhead RGB camera publishes images at
`/overhead_camera/image_raw` and calibration information at
`/overhead_camera/camera_info`. It uses 640 × 480 resolution at 15 Hz.
To check that frames are arriving inside the container, run:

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

With the simulation running, sort the blocks by color from a sourced ROS shell
inside the container:

```bash
export PATH="/opt/so101-ik/bin:$PATH"
ros2 run so101_description pick_block.py
```

Add `--ros-args -p color:=red` to sort only red blocks. Pickup uses the
overhead detections for the block and matching bin, then refines the grasp
with the wrist camera.
