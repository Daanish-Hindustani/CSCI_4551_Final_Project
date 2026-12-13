from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('so101_perception')) / 'config' / 'perception.yaml'
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/overhead_camera/image_raw'),
        DeclareLaunchArgument('overhead_world', default_value=''),
        Node(
            package='so101_perception',
            executable='vision_node',
            parameters=[str(config), {
                'use_sim_time': use_sim_time,
                'overhead_world': ParameterValue(
                    LaunchConfiguration('overhead_world'), value_type=str),
            }],
            remappings=[
                ('image', LaunchConfiguration('image_topic')),
                ('camera_info', '/overhead_camera/camera_info'),
                ('wrist_image', '/wrist_camera/image_raw'),
            ],
            output='screen',
        ),
    ])
