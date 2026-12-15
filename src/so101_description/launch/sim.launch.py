"""
sim.launch.py has three main functions.
1. simulation_description() -> this prepares the urdf files and robot model for simulation
2. randomized_world() -> writes a copy of the world with the bins and blocks in random slots
3. generate_launch_description() -> this starts the nodes.
"""
import itertools
import math
import os
import random
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

COLORS = ("red", "green", "blue")

# Candidate (x, y) centers in meters, in the world frame (the robot base is at the origin and
# its shoulder pan axis is at x = 0.0388). Specially picked slots for bins and blocks that
# are guaranteed to be reachable.
BIN_SLOTS = [
    (0.176, -0.197), (0.215, -0.163), (0.245, -0.122), (0.267, -0.075), (0.277, -0.026),
    (0.277, 0.026), (0.267, 0.075), (0.245, 0.122), (0.215, 0.163), (0.176, 0.197),
]
BLOCK_SLOTS = [
    (0.126, -0.097), (0.158, -0.053), (0.169, 0.000), (0.158, 0.053), (0.126, 0.097),
    (0.173, -0.112), (0.203, -0.060), (0.214, 0.000), (0.203, 0.060), (0.173, 0.112),
]
KEEP_OUT = {"bin": 0.045, "block": 0.02}
CLEARANCE = {("bin", "bin"): 0.01, ("bin", "block"): 0.025, ("block", "block"): 0.035}

def simulation_description(package_share):
    # This just gets the urdf files
    robot = ET.parse(package_share / "urdf" / "so101.urdf").getroot()

    # This Renames the mesh files so Gazebo can find it
    for mesh in robot.iter("mesh"):
        filename = mesh.attrib["filename"]
        mesh.set("filename", str(package_share / filename.removeprefix("package://so101_description/")))

    # adds XML elements to the robot’s URDF and describes how ros2 can command and read its joints.
    ET.SubElement(robot, "link", name="world")
    anchor = ET.SubElement(robot, "joint", name="world_to_base", type="fixed")
    ET.SubElement(anchor, "parent", link="world")
    ET.SubElement(anchor, "child", link="base_link")
    control = ET.SubElement(robot, "ros2_control", name="SO101", type="system")
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "gz_ros2_control/GazeboSimSystem"

    # Finds every rev joint and adds ros2_control config
    for joint in robot.findall("joint[@type='revolute']"):
        controlled_joint = ET.SubElement(control, "joint", name=joint.attrib["name"])
        ET.SubElement(controlled_joint, "command_interface", name="position")
        position = ET.SubElement(controlled_joint, "state_interface", name="position")
        ET.SubElement(position, "param", name="initial_value").text = "0.0"
        ET.SubElement(controlled_joint, "state_interface", name="velocity")

    # Adding gazebo plugin 
    gazebo = ET.SubElement(robot, "gazebo")
    plugin = ET.SubElement(
        gazebo,
        "plugin",
        filename="libgz_ros2_control-system.so",
        name="gz_ros2_control::GazeboSimROS2ControlPlugin",
    )
    ET.SubElement(plugin, "parameters").text = str(package_share / "config/controllers.yaml")
    return ET.tostring(robot, encoding="unicode")


def far_apart(a, kind_a, b, kind_b):
    """True if two slot centers leave the required clearance between their objects."""
    needed = KEEP_OUT[kind_a] + KEEP_OUT[kind_b] + CLEARANCE[tuple(sorted((kind_a, kind_b)))]
    return math.dist(a, b) >= needed


def choose_layout(rng):
    """Pick three bin slots and three block slots that keep clear of each other, and give each a color."""
    layouts = []
    for bins in itertools.combinations(BIN_SLOTS, 3):
        if not all(far_apart(a, "bin", b, "bin") for a, b in itertools.combinations(bins, 2)):
            continue
        free = [block for block in BLOCK_SLOTS if all(far_apart(block, "block", b, "bin") for b in bins)]
        for blocks in itertools.combinations(free, 3):
            if all(far_apart(a, "block", b, "block") for a, b in itertools.combinations(blocks, 2)):
                layouts.append((bins, blocks))
    bins, blocks = rng.choice(layouts)
    return dict(zip(COLORS, rng.sample(bins, 3))), dict(zip(COLORS, rng.sample(blocks, 3)))


def randomized_world(package_share, seed):
    """
    Write a copy of bench.sdf with the bins and blocks moved to random slots.
    Returns the new world's path and a description of the layout.
    """
    bins, blocks = choose_layout(random.Random(seed))
    world = ET.parse(package_share / "worlds/bench.sdf")
    for kind, slots in (("bin", bins), ("block", blocks)):
        for color, (x, y) in slots.items():
            pose = world.find(f".//model[@name='{color}_{kind}']/pose")
            z = pose.text.split()[2]
            pose.text = f"{x} {y} {z} 0 0 {math.atan2(y, x):.4f}"
    handle, path = tempfile.mkstemp(prefix="so101_bench_", suffix=".sdf")
    os.close(handle)
    world.write(path, encoding="utf-8", xml_declaration=True)
    layout = ", ".join(
        f"{color} {kind} ({x:.3f}, {y:.3f})"
        for kind, slots in (("bin", bins), ("block", blocks))
        for color, (x, y) in slots.items()
    )
    return path, layout


def launch_world(context, package_share):
    """Start the Gazebo server and the vision node on the (possibly randomized) world."""
    world = str(package_share / "worlds/bench.sdf")
    messages = []
    if LaunchConfiguration("randomize_layout").perform(context).lower() == "true":
        # With no seed given, pick one and print it so the same layout can be launched again.
        seed = LaunchConfiguration("layout_seed").perform(context) or str(random.randrange(1_000_000))
        world, layout = randomized_world(package_share, seed)
        messages.append(LogInfo(msg=f"Layout (layout_seed:={seed}): {layout}"))
    return messages + [
        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", world],
            output="screen",
            on_exit=Shutdown(reason="Gazebo server stopped"),
        ),
        # The vision node reads the camera pose and object heights from the world file
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("so101_perception")) / "launch" / "perception.launch.py")),
            launch_arguments={"overhead_world": world}.items(),
        ),
    ]


def generate_launch_description():
    # Retrieves the robots description 
    package_share = Path(get_package_share_directory("so101_description"))
    # Builds the URDF with simulation settings
    description = ParameterValue(simulation_description(package_share), value_type=str)

    return LaunchDescription([
        # This uses the gui to launch Gazebo in a window for us to use
        DeclareLaunchArgument("gui", default_value="true"),
        # Bins and blocks start in random slots unless randomize_layout:=false (the layout in bench.sdf).
        # Set layout_seed to repeat a layout; the launch log prints the seed it used.
        DeclareLaunchArgument("randomize_layout", default_value="true"),
        DeclareLaunchArgument("layout_seed", default_value=""),
        # Starts the Gazebo server and the vision node (from the perception package)
        OpaqueFunction(function=launch_world, args=[package_share]),
        ExecuteProcess(
            cmd=["gz", "sim", "-g"],
            condition=IfCondition(LaunchConfiguration("gui")),
            output="screen",
        ),
        # Node1: This is a message bridge which sends info from camera and clock from gazebo to ROS
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/overhead_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                "/wrist_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
        ),
        # Node2: This publishes the positions and orientations of the robot links
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": True}],
        ),
        # Node3: This takes the robot description from the robot_description topic and creates the robot in the gazebo
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-world", "bench", "-name", "so101", "-topic", "robot_description"],
            output="screen",
        ),
        # Node4: Creates the controllers defines in the controllers.yaml
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster", "arm_controller", "gripper_controller",
                "--controller-manager-timeout", "60", "--switch-timeout", "60",
            ],
            output="screen",
        ),
    ])
