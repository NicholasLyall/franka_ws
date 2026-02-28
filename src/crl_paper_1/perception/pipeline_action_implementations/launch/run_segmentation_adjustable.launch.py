from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("pipeline_action_implementations")
    default_params = os.path.join(pkg_share, "config", "run_segmentation_adjustable_params.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to ROS2 parameters file",
            ),
            Node(
                package="pipeline_action_implementations",
                executable="run_segmentation_server_adjustable",
                name="run_segmentation_server_adjustable",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
