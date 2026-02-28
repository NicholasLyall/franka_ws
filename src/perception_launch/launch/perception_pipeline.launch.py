#!/usr/bin/env python3
"""
Single launch file for full perception pipeline:
  1. Azure Kinect driver
  2. bgra_to_bgr_node  (Python node that converts BGRA->BGR with correct QoS)
  3. aruco_opencv tracker for hand-eye calibration
"""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    calib = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('perception_launch'),
                'kinect_calib.launch.py'
            )
        )
    )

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

    # Python node: subscribes /k4a/rgb/image_raw (RELIABLE+TRANSIENT_LOCAL QoS),
    # converts BGRA->BGR, publishes /k4a/rgb/image_bgr
    bgra_to_bgr = Node(
        package='perception_launch',
        executable='bgra_to_bgr_node.py',
        name='bgra_to_bgr',
        output='screen',
    )

    board_desc = os.path.join(
        get_package_share_directory('perception_launch'),
        'config', 'board_descriptions.yaml'
    )

    aruco = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        parameters=[{
            'cam_base_topic': '/k4a/rgb/image_bgr',
            'image_is_rectified': True,
            'marker_dict': '5X5_250',
            'marker_size': 0.051,
            'publish_tf': True,
            'board_descriptions_path': board_desc,
        }],
    )

    return LaunchDescription([calib, kinect, bgra_to_bgr, aruco])
