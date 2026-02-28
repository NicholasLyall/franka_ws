#!/usr/bin/env python3
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1) Start your robot's MoveIt! stack (adjust package/name as needed)
    robot_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('franka_fr3_moveit_config'),
                'launch','moveit.launch.py'
            )
        ),
        launch_arguments={
            'robot_ip': '192.168.1.10',
            'load_gripper': 'true',
            'use_fake_hardware': 'false',
        }.items(),
    )

    # 2) Start your tracking system — e.g. ArUco tracker on /k4a/rgb/image_rect_mono
    aruco_tracker = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        parameters=[{
            'cam_base_topic': '/k4a/rgb/image_rect_mono',
            'image_is_rectified': True,
            'marker_dict': '5X5_250',
            'marker_size': 0.051,          # m, from your printed board
            'publish_tf': True,
        }],
    )

    # 3) Include easy_handeye2's calibration GUI
    calib_pkg = get_package_share_directory('easy_handeye2')
    calibrate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(calib_pkg, 'launch', 'calibrate.launch.py')
        ),
        launch_arguments={
            'calibration_type':    'eye_on_base',  # or eye_in_hand
            'name':                'fr3_k4a_calib',
            'robot_base_frame':    'base_link',
            'robot_effector_frame':'ee_link',
            'tracking_base_frame': 'camera_link',
            'tracking_marker_frame':'marker_0',
            'freehand_robot_movement':'false',
        }.items(),
    )

    return LaunchDescription([
        robot_moveit,      # :contentReference[oaicite:2]{index=2}
        aruco_tracker,     # :contentReference[oaicite:3]{index=3}
        calibrate,         # :contentReference[oaicite:4]{index=4}
    ])
