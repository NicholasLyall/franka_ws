from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    k4a_node = Node(
        package="azure_kinect_ros2_driver",
        executable="azure_kinect_node",
        name="k4a_ros2_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            # The serial number of the sensor this node should connect to.
            {"sensor_sn": ""},

            # True if depth camera should be enabled.
            {"depth_enabled": True},

            # Depth mode: NFOV_2X2BINNED | NFOV_UNBINNED | WFOV_2X2BINNED | WFOV_UNBINNED | PASSIVE_IR
            {"depth_mode": "NFOV_UNBINNED"},

            # True if color camera should be enabled.
            {"color_enabled": True},

            # RGB format: bgra | jpeg
            {"color_format": "bgra"},

            # RGB resolution: 720P | 1080P | 1440P | 1536P | 2160P | 3072P
            {"color_resolution": "720P"},

            # FPS for RGB & Depth: 5 | 15 | 30
            {"fps": 5},

            # Publish a PointCloud2 based on depth (requires depth_enabled=true; not valid with PASSIVE_IR).
            {"point_cloud": True},

            # Add RGB colors to the point cloud (requires point_cloud=true and color_enabled=true).
            {"rgb_point_cloud": False},

            # Render RGB point cloud in depth frame (True) or RGB frame (False).
            # True → matches depth resolution; False → matches RGB resolution.
            {"point_cloud_in_depth_frame": True},

            # Prefix prepended to TF frame IDs.
            {"tf_prefix": ""},

            # Path to an .mkv recording to play instead of a live device.
            {"recording_file": ""},

            # Rewind recording at EOF if True.
            {"recording_loop_enabled": False},

            # Publish body joints as a marker array.
            {"body_tracking_enabled": False},

            # Temporal smoothing of body joints [0..1].
            {"body_tracking_smoothing_factor": 0.0},

            # Desired IMU message rate; set 0 for full 1.6 kHz (default).
            {"imu_rate_target": 1},

            # Convert IR image to mono8 for visualization/processing.
            {"rescale_ir_to_mono8": False},

            # Scaling factor for IR→mono8 (0.5–1 with illumination; 10 for passive IR).
            {"ir_mono8_scaling_factor": 1.0},

            # Wired sync: 0=OFF, 1=MASTER, 2=SUBORDINATE
            {"wired_sync_mode": 0},

            # Delay subordinate camera off master in usec.
            {"subordinate_delay_off_master_usec": 0},
        ],
    )

    # Rectify RGB images in-place under /k4a/rgb/*
    # QoS overrides needed because Azure Kinect driver publishes with BEST_EFFORT (sensor QoS)
    image_proc_rgb = Node(
        package="image_proc",
        executable="image_proc",
        name="image_proc",          # don’t set a global __node rename (multiple components launch inside)
        namespace="k4a/rgb",        # subscribes to /k4a/rgb/image_raw + /k4a/rgb/camera_info
        remappings=[
            ("image", "image_raw"),
            ("camera_info", "camera_info"),
            # Outputs appear on demand:
            #   /k4a/rgb/image_rect
            #   /k4a/rgb/image_rect_color
            #   /k4a/rgb/image_rect_mono
        ],
        parameters=[{
            "qos_overrides./k4a/rgb/image_raw.subscription.reliability": "reliable",
            "qos_overrides./k4a/rgb/image_raw.subscription.durability": "transient_local",
            "qos_overrides./k4a/rgb/camera_info.subscription.reliability": "reliable",
            "qos_overrides./k4a/rgb/camera_info.subscription.durability": "transient_local",
        }],
        output="screen",
    )

    ld.add_action(k4a_node)
    ld.add_action(image_proc_rgb)
    return ld
