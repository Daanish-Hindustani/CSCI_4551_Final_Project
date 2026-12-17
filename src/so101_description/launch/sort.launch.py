"""Launch the simulation and sort blocks by color."""

import os
from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_sorting(context):
    python = Path(LaunchConfiguration("sorter_python").perform(context)).expanduser().absolute()
    if not python.is_file() or not os.access(python, os.X_OK):
        raise RuntimeError(f"Sorter Python is missing or not executable: {python}. Follow the README setup.")

    return [
        Node(
            package="so101_description",
            executable="pick_block.py",
            prefix=quote(str(python)),
            parameters=[{"color": ParameterValue(LaunchConfiguration("color"), value_type=str)}],
            output="screen",
        ),
    ]


def generate_launch_description():
    sim_launch = Path(get_package_share_directory("so101_description")) / "launch" / "sim.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("color", default_value="", description="Block color to sort. Empty sorts all colors."),
        DeclareLaunchArgument(
            "sorter_python",
            default_value=str(Path.cwd() / ".venv/bin/python"),
            description="Path to the Python executable in the sorter's virtual environment.",
        ),
        OpaqueFunction(function=launch_sorting),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sim_launch))),
    ])
