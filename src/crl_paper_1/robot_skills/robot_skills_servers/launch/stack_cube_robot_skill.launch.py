from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_skills_servers")
    default_params = os.path.join(pkg_share, "config", "stack_cube_robot_skill_params.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to ROS2 parameters file",
            ),
            Node(
                package="robot_skills_servers",
                executable="stack_cube_robot_skill_server",
                name="stack_cube_robot_skill_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
