from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_skills_api_server")
    default_config = os.path.join(pkg_share, "config", "server_config.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_config,
                description="Path to ROS2 parameters file",
            ),
            Node(
                package="robot_skills_api_server",
                executable="robot_skills_api_server",
                name="robot_skills_api_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
