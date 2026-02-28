""" Static transform publishers for robot + camera TF tree """
""" NOTE: camera_base attachment updated after recalibration with sensor_frame=camera_base """
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # Hand-eye calibration (2026-02-27): panda_link0 -> camera_base
    # Composed from: T(panda_link0->rgb_camera_link) x inv(T(camera_base->rgb_camera_link))
    # Reprojection error of source calibration: 0.0404m, 0.0412 rad
    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="log",
        arguments=[
            "--frame-id", "panda_link0",
            "--child-frame-id", "camera_base",
            "--x", "0.8518",
            "--y", "-1.3174",
            "--z", "0.5146",
            "--qx", "-0.0540",
            "--qy", "0.0499",
            "--qz", "0.7284",
            "--qw", "0.6812",
        ],
    )

    # MoveIt planning expects a world frame; panda_link0 is the actual robot root
    world_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="log",
        arguments=[
            "--frame-id", "panda_link0",
            "--child-frame-id", "world",
            "--x", "0", "--y", "0", "--z", "0",
            "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
        ],
    )

    # base frame alias used by object_detection_service and some MoveIt configs
    base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="log",
        arguments=[
            "--frame-id", "panda_link0",
            "--child-frame-id", "base",
            "--x", "0", "--y", "0", "--z", "0",
            "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
        ],
    )

    return LaunchDescription([camera_tf, world_tf, base_tf])
