"""
sim.launch.py has two main functions.
1. simulation_description() -> this prepares the urdf files and robot model for simulation
2. generate_launch_description() -> this starts the nodes.
"""
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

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


def generate_launch_description():
    # Retrieves the robots description 
    package_share = Path(get_package_share_directory("so101_description"))
    # Builds the URDF with simulation settings
    description = ParameterValue(simulation_description(package_share), value_type=str)
    # Vision package
    perception_launch = Path(get_package_share_directory("so101_perception")) / "launch" / "perception.launch.py"

    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster", "arm_controller", "gripper_controller",
            "--controller-manager-timeout", "60", "--switch-timeout", "60",
        ],
        output="screen",
    )

    def start_sorter(event, context):
        python = LaunchConfiguration("sorter_python").perform(context)
        if context.is_shutdown or not python:
            return []
        if event.returncode != 0:
            return [Shutdown(reason="Controller startup failed")]

        sorter = Path(get_package_prefix("so101_description")) / "lib/so101_description/pick_block.py"
        return [ExecuteProcess(cmd=[python, str(sorter)], name="pick_block", output="screen")]

    return LaunchDescription([
        # This uses the gui to launch Gazebo in a window for us to use
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("sorter_python", default_value=""),
        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", str(package_share / "worlds/bench.sdf")],
            output="screen",
            on_exit=Shutdown(reason="Gazebo server stopped"),
        ),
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
        # launches world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perception_launch)),
            launch_arguments={"overhead_world": str(package_share / "worlds/bench.sdf")}.items(),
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
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=start_sorter)),
        controllers,
    ])
