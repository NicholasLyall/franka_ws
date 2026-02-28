"""
Robot launch file — run this first, always.

Launches:
  - MoveIt + move_group + RViz
  - robot_state_publisher, ros2_control, joint controllers
  - Panda gripper action server
  - kinect_calib static TFs (panda_link0 -> camera_base / world / base)
  - Azure Kinect driver (publishes RGB, depth, point cloud)
  - MTC pick cube action server

Usage:
  source /home/wah-hoo-wa/franka_ws/install/setup.bash
  ros2 launch main_launch_files robot.launch.py robot_ip:=192.168.1.162
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        description='Hostname or IP address of the robot.')

    robot_ip = LaunchConfiguration('robot_ip')

    # --- MoveIt + RViz + controllers + gripper + kinect_calib TFs ---
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mtc_executor_servers'),
            'launch', 'moveit.launch.py')),
        launch_arguments={
            'robot_ip': robot_ip,
            'load_gripper': 'true',
        }.items(),
    )

    # --- Azure Kinect driver ---
    kinect = Node(
        package='azure_kinect_ros2_driver',
        executable='azure_kinect_node',
        name='k4a_ros2_node',
        output='screen',
        parameters=[
            {'depth_enabled': True},
            {'depth_mode': 'NFOV_UNBINNED'},
            {'color_enabled': True},
            {'color_format': 'bgra'},
            {'color_resolution': '720P'},
            {'fps': 15},
            {'point_cloud': True},
            {'rgb_point_cloud': True},
            {'point_cloud_in_depth_frame': True},
            {'tf_prefix': ''},
            {'wired_sync_mode': 0},
            {'imu_rate_target': 0},
        ],
    )

    # --- MTC pick cube action server ---
    mtc_pick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mtc_executor_servers'),
            'launch', 'mtc_pick_cube_v2_server.launch.py')),
        launch_arguments={
            'robot_ip': robot_ip,
            'load_gripper': 'true',
        }.items(),
    )

    # --- Camera viewer window ---
    camera_view = ExecuteProcess(
        cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/k4a/rgb/image_raw'],
        output='log',
    )

    return LaunchDescription([
        robot_ip_arg,
        moveit,
        kinect,
        mtc_pick,
        camera_view,
    ])
