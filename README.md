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

## Experimental wrist-camera pickup and release

Rebuild the Docker image after pulling these changes and start the simulation as
above. In another terminal run:

```bash
docker exec -it so101-jazzy bash
source /workspace/install/setup.bash
ros2 run so101_description pick_block
```

The node moves to approximate block and bin coordinates with IK, then uses the
wrist camera and OpenCV color contours to correct the gripper position before
picking and releasing. Coordinates are meters in the robot base frame. The
current defaults correspond to the green block and green bin in the world file.
The node plans reachable viewpoints that should put the expected block in the
wrist image. It checks the observed contour before descending and saves the
annotated wrist frame to `/tmp/so101-wrist-block.png` inside the container. It plans
Cartesian waypoints along the descent and checks the measured gripper pose
against the visual target before closing. It
requires wrist-camera confirmation of the bin and measured tool alignment with
the supplied opening center before opening.
For example, to target the red block and bin:

```bash
ros2 run so101_description pick_block --ros-args -p color:=red \
  -p x:=0.18 -p y:=-0.055 -p bin_x:=0.19 -p bin_y:=-0.135
```

The fixed `x`, `y`, `bin_x`, and `bin_y` parameters are the inputs an overhead
camera can supply in a future integration. `grasp_z`, `grasp_yaw_offset_deg` (default 90°), `approach_height`,
`release_z`, `open`, and `closed` control the motion. `block_plane_z` and
`bin_plane_z` are the assumed heights of the colored surfaces used to project
camera pixels onto the table. `align_tolerance`, `max_steps`,
and `min_area` tune alignment. Check the camera feed with:

```bash
ros2 topic hz /wrist_camera/image_raw
```

This is experimental: it uses the matching color contour whose projected center
is closest to the supplied coordinates, within 5 cm. It assumes a flat
surface at a known height, and does not detect collisions or verify a grasp or
release. A held block can obscure or be mistaken for the matching bin. The
URDF camera mounting transform and projection code must be updated together if
the camera moves. The previous pickup test completed its motion but did not
lift the block; simulated gripper contact still needs tuning. The blocks and bins are grouped closer to the base to give the arm more reach margin. The node checks the release pose
before picking up the block. Watch Gazebo and stop the robot
if needed. The Docker image installs the IK dependencies in `/opt/so101-ik`; a
native installation needs the same Python environment and ROS packages.
