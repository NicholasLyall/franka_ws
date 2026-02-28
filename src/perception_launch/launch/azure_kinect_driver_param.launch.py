from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get the path to the package's share directory
    package_share_directory = get_package_share_directory('perception_launch')
    param_file_path = os.path.join(package_share_directory, 'config', 'azure_kinect_params.yaml')

    ld = LaunchDescription()

    k4a_node = Node(
        package="azure_kinect_ros2_driver",
        executable="azure_kinect_node",
        name="k4a_ros2_node",
        output="screen",
        emulate_tty=True,
        parameters=[param_file_path],  # Load parameters from YAML file
        arguments=[
            '--ros-args',
            '-p', 'publish_imu:=false',
            '-p', 'publish_ir:=false'
        ]
    )

    ld.add_action(k4a_node)

    return ld
