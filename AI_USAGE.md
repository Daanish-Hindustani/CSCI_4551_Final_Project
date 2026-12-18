
## How We Used AI

Our team used Gemini AI to explore how to structure the project, design technical components, and troubleshoot issues. We wrote the project code by hand and used AI generated examples as references for specific tasks, such as calling OpenCV functions and structuring the ROS 2 perception package’s and setup.py.

## Prompts

### ROS 2 workspace

**Prompt**

```text
How should we structure a ROS 2 workspace for an SO-101 arm in Gazebo, including robot description, perception, and pick-and-place control?
```

### Color detection

**Prompt**

```text
How can we use OpenCV to detect red, green, and blue blocks and distinguish them from matching bins by apparent size?
```

### Wrist camera projection

**Prompt**

```text
Given a wrist camera pixel, camera intrinsics, and the camera pose from forward kinematics, how do we find the point where the viewing ray intersects the top of the block?
```

### Viewing pose selection

**Prompt**

```text
How can we use inverse kinematics to choose a reachable viewing pose that keeps the target block away from the image edges?
```

### Missing wrist frames

**Prompt**

```text
Gazebo shows the wrist camera image, but the ROS 2 perception node is receiving no frames. How can we diagnose the bridge, topic remapping, and QoS settings?
```

### Robokin and Placo

**Prompt**

```text
How can we use Robokin's Placo helpers to solve inverse kinematics for the SO-101 and check whether the solution reaches the target?
```

### ROS 2 perception package setup

**Prompt**

```text
What should setup.py include for a ROS 2 ament_python perception package so colcon installs its launch files, YAML configuration, and vision node?
```

### OpenCV calls for color masks and contours

**Prompt**

```text
Which OpenCV functions should we use to turn a BGR camera frame into a red mask, remove speckle noise, and measure each detected blob?
```
