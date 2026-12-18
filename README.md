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

### Technical Components

We built a robotic block sorter using the SO-101 arm, an open-source robotic arm developed by The Robot Studio. The overhead camera is able to view the workspace and use HSV color segmentation to detect red, green, and blue blocks, as well as their matching-colored bins. While the wrist camera can provide more information on depth and positioning of the blocks. The perception node publishes the 3D position of objects to be used for pick-and-place logic. Inverse kinematics then computes joint angles needed to reach the block, and forward kinematics to check where the arm ends up. The ultimate goal is for the robotic arm to pick up the blocks and individually place them into the bin of the same color.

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

## Overhead Camera

The overhead camera gives a top-down view of the workspace. It is used to find and locate every block and bin before a pick. The detection code is in `detection.py` in the `so101_perception` package, and `vision_node.py` publishes the results.

### Color Detection

Each frame is converted to HSV and thresholded once for each color. Red needs two ranges because its hue wraps around at 180 (OpenCV hues run from 0 to 179):

```py
COLOR_RANGES = {
    'red': [((0, 100, 50), (10, 255, 255)), ((170, 100, 50), (179, 255, 255))],
    'green': [((35, 80, 40), (85, 255, 255))],
    'blue': [((95, 100, 40), (135, 255, 255))],
}
```

`color_candidates` removes speckle noise from the mask with a 3x3 morphological opening and extracts the outer contours. We then drop any contour smaller than 100 px² and returns the centroid of each blob that remains:

```py
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
for contour in contours:
    if cv2.contourArea(contour) < min_area:
        continue
    moments = cv2.moments(contour)
    if moments['m00']:
        centers.append(([moments['m10'] / moments['m00'],
                         moments['m01'] / moments['m00'], 1.0], contour))
```

### Block or Bin

Seen from above, a block and a bin are both squares, so each blob is classified by its size. `find_objects` takes the blob's width as the longer side of its minimum-area rotated rectangle, so the object's rotation doesn't change the result. It compares that width with the width the pinhole camera model predicts for each object:

$$w_{expected} = f_x\frac{W}{z_{cam} - z_{top}}$$

Here $W$ is the object's physical width, $z_{top}$ is the height of its top surface, $z_{cam}$ is the camera height and $f_x$ is the focal length. The blob gets the label (block or bin) whose expected width is closest:

```py
width_px = max(cv2.minAreaRect(contour)[1])
kind, width, top = min(
    models, key=lambda model: abs(
        width_px - model[1] * k[0, 0] / (camera[2] - model[2])))
```

The object dimensions and the camera pose are read from `bench.sdf`. The intrinsics $K$ come from the camera's `camera_info` topic.

### Localization

A single camera gives no depth. Instead, each centroid is back-projected through $K^{-1}$ into a ray and rotated into the world frame. The ray is then intersected with the horizontal plane at the object's known top height, which assumes the objects sit flat on the table:

```py
ray = camera_pose[:3, :3] @ np.linalg.solve(k, pixel)
point = camera + ray * ((top - camera[2]) / ray[2])
```

This gives the center of each object's top surface in the robot base frame. The detections are published to `/vision_node/overhead_objects` as a JSON list of `[color, kind, [x, y, z], width]` entries, which `pick_block.py` reads.

### Edge Cases

The task logic in `pick_block.py` checks the detections before acting on them:

- Before each decision, the arm parks out of the camera's view and waits for three new detection messages, so the arm can't hide a block or bin.
- If a block's color has no detected bin, the robot stops instead of guessing.
- After each place, the robot looks again and stops if the block is still at its pickup position.

Other combinations, such as two bins of the same color, are not handled. The simulated bench always has exactly one block and one bin of each color in the same initial positions at the moment.

## Wrist CV

We use ROS 2's `cv_bridge` to convert wrist camera messages to OpenCV images. OpenCV thresholds the frames in HSV, cleans the masks with a 3×3 morphological opening, and measures each contour's centroid and rotated bounding box. The picker filters blobs by the target color, expected image position, and apparent size.

NumPy projects the remaining centroids onto the estimated block top plane. In `project_targets`, `k` is the camera intrinsic matrix from `camera_info`, and `camera` is the pose in the robot base frame computed from forward kinematics and the fixed camera mount.
```py
rays = camera[:3, :3] @ np.linalg.solve(k, np.array(pixels).T)
rays = rays[:, np.abs(rays[2]) >= 1e-6]
distances = (plane_z - camera[2, 3]) / rays[2]
visible = distances > 0
return camera[:2, 3] + (rays[:2, visible] * distances[visible]).T
```
The picker uses the closest projected point within 5 cm of the overhead estimate to refine the grasp's X and Y coordinates. The overhead estimate supplies the height.
