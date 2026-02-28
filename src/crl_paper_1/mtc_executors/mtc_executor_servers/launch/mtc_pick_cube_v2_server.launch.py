from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import DeclareLaunchArgument
import os
import yaml


def load_yaml(package_name, file_path):
    abs_path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(abs_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    # --- Robot hardware arguments ---
    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip', default_value='dont-care',
        description='Hostname or IP address of the robot')
    use_fake_hw_arg = DeclareLaunchArgument(
        'use_fake_hardware', default_value='false',
        description='Use fake hardware')
    fake_sensor_commands_arg = DeclareLaunchArgument(
        'fake_sensor_commands', default_value='false',
        description="Fake sensor commands. Only valid when use_fake_hardware is true")
    load_gripper_arg = DeclareLaunchArgument(
        'load_gripper', default_value='true',
        description='Whether to load the gripper or not (true or false)')
    # --- MTC / MoveIt group arguments ---
    arm_group_arg = DeclareLaunchArgument(
        'arm_group', default_value='panda_arm',
        description='MoveIt arm planning group name')
    eef_group_arg = DeclareLaunchArgument(
        'eef_group', default_value='hand',
        description='MoveIt end-effector group name')
    ik_frame_arg = DeclareLaunchArgument(
        'ik_frame', default_value='panda_hand_tcp',
        description='IK solver frame')
    pre_grasp_height_arg = DeclareLaunchArgument(
        'pre_grasp_height', default_value='0.15',
        description='Height above cube center for overhead pre-grasp (meters)')

    # --- Robot description (URDF via xacro) ---
    urdf_xacro = os.path.join(
        get_package_share_directory('franka_description'),
        'robots', 'panda_arm_platform.urdf.xacro')
    srdf_xacro = os.path.join(
        get_package_share_directory('franka_moveit_config'),
        'srdf', 'panda_arm_platform.srdf.xacro')

    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', urdf_xacro,
                ' hand:=',                LaunchConfiguration('load_gripper'),
                ' camera:=false',
                ' robot_ip:=',            LaunchConfiguration('robot_ip'),
                ' use_fake_hardware:=',   LaunchConfiguration('use_fake_hardware'),
                ' fake_sensor_commands:=', LaunchConfiguration('fake_sensor_commands'),
            ]),
            value_type=str)
    }

    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', srdf_xacro,
                ' hand:=', LaunchConfiguration('load_gripper'),
                ' camera:=false'
            ]),
            value_type=str)
    }

    # --- MoveIt configuration ---
    kinematics_yaml = load_yaml('franka_moveit_config', 'config/kinematics.yaml')

    ompl_planning_pipeline_config = {
        'move_group': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters':
                'default_planner_request_adapters/AddTimeOptimalParameterization '
                'default_planner_request_adapters/ResolveConstraintFrames '
                'default_planner_request_adapters/FixWorkspaceBounds '
                'default_planner_request_adapters/FixStartStateBounds '
                'default_planner_request_adapters/FixStartStateCollision '
                'default_planner_request_adapters/FixStartStatePathConstraints',
            'start_state_max_bounds_error': 0.1,
        }
    }
    ompl_planning_yaml = load_yaml('franka_moveit_config', 'config/ompl_planning.yaml')
    ompl_planning_pipeline_config['move_group'].update(ompl_planning_yaml)
    ompl_planning_pipeline_config['move_group']['panda_arm']['default_planner_config'] = 'RRTConnectkConfigDefault'

    moveit_controllers_yaml = load_yaml('franka_moveit_config', 'config/panda_controllers.yaml')
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_controllers_yaml,
        'moveit_controller_manager':
            'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }

    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # --- Action server node ---
    server_node = Node(
        package='mtc_executor_servers',
        executable='mtc_pick_cube_v2',
        name='mtc_pick_cube_v2_server',
        output='screen',
        ros_arguments=['--log-level', 'DEBUG'],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            {'arm_group':        LaunchConfiguration('arm_group')},
            {'eef_group':        LaunchConfiguration('eef_group')},
            {'ik_frame':         LaunchConfiguration('ik_frame')},
            {'pre_grasp_height': LaunchConfiguration('pre_grasp_height')},
        ]
    )

    return LaunchDescription([
        robot_ip_arg,
        use_fake_hw_arg,
        fake_sensor_commands_arg,
        load_gripper_arg,
        arm_group_arg,
        eef_group_arg,
        ik_frame_arg,
        pre_grasp_height_arg,
        server_node,
    ])
