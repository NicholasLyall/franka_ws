from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    ld = LaunchDescription()

    # Azure Kinect ROS2 node
    k4a_node = Node(
        package="azure_kinect_ros2_driver",
        executable="azure_kinect_node",
        name="k4a_ros2_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            {"sensor_sn": ""},
            {"depth_enabled": True},
            {"depth_mode": "NFOV_UNBINNED"},
            {"color_enabled": True},
            {"color_format": "bgra"},
            {"color_resolution": "720P"},
            {"fps": 5},
            {"point_cloud": True},
            {"rgb_point_cloud": True},
            {"point_cloud_in_depth_frame": False},
            {"tf_prefix": ""},
            {"recording_file": ""},
            {"recording_loop_enabled": False},
            {"body_tracking_enabled": False},
            {"body_tracking_smoothing_factor": 0.0},
            {"imu_rate_target": 1},
            {"rescale_ir_to_mono8": False},
            {"ir_mono8_scaling_factor": 1.0},
            {"wired_sync_mode": 0},
            {"subordinate_delay_off_master_usec": 0},
            {"disable_streaming_indicator": False},
            {"depth_delay_off_color_usec": 0},
        ],
        arguments=[
            '--ros-args',
            '-p', 'publish_imu:=false',
            '-p', 'publish_ir:=false'
        ]
    )

    # Image processing container for RGB camera
    image_proc_container = ComposableNodeContainer(
        name='k4a_rgb_image_proc_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            # Debayer node for RGB
            ComposableNode(
                package='image_proc',
                plugin='image_proc::DebayerNode',
                name='DebayerNode',
                remappings=[
                    ('image_raw', '/k4a/rgb/image_raw'),
                    ('camera_info', '/k4a/rgb/camera_info'),
                    ('image_mono', '/k4a/rgb/image_mono'),
                    ('image_color', '/k4a/rgb/image_color'),
                ]
            ),
            # Rectify node for RGB
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='RectifyNode',
                remappings=[
                    ('image_mono', '/k4a/rgb/image_mono'),
                    ('camera_info', '/k4a/rgb/camera_info'),
                    ('image_rect', '/k4a/rgb/image_rect'),
                ]
            )
        ],
        output='screen'
    )

    ld.add_action(k4a_node)
    ld.add_action(image_proc_container)

    return ld
