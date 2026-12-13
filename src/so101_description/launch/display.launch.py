""" 
This file loads the SO-101 robot into RViz, configures robot joints, and provides a slide for use to test the robot.
"""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    package_share = Path(get_package_share_directory("so101_description"))
    urdf = (package_share / "urdf" / "so101.urdf").read_text(encoding="utf-8")

    return LaunchDescription([
        # This node gets the URDF and joint states to publish link transformations
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}],
        ),
        # This node provides sliders for joints so we can test the robot
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
        ),
        # This node configures rviz so we can display the robot
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(package_share / "rviz" / "so101.rviz")],
        ),
    ])
