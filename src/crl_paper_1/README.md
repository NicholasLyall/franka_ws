# CRL Paper 1

## Structure

```text
# robot1_system.launch.py
def generate_launch_description():
    # Components for robot computer
    mtc_executors = Node(
        package='mtc_skill_executors',
        executable='pick_cube_executor',
        # ...
    )
    
    # Components for workstation (launched separately or via SSH)
    robot_manager = Node(
        package='robot_manager',
        executable='robot_manager_node',
        # ...
    )
```

## Final Recommended Structure
```
crl_paper_1/
│
├── interfaces/                          # All interfaces together
│   ├── object_pointcloud_msgs/
│   ├── robot_manager_msgs/              # High-level actions (agent calls these)
│   └── mtc_executor_msgs/               # Low-level actions (robot manager calls these)
│
├── perception/
│   ├── object_pointcloud_server/        # ROS2 service node
│   ├── perception_logic/                # Proper Python package
│   └── perception_debug_tools/          # Debug/test nodes
│
├── robot_control/
│   ├── robot_manager/                   # Python orchestrator (action server)
│   │   ├── robot_manager/
│   │   │   ├── robot_manager_node.py
│   │   │   ├── pipelines/              # Per-action pipelines
│   │   │   └── state_manager.py
│   │   └── launch/
│   │
│   └── mtc_executors/                   # C++ MTC implementations (action servers)
│       ├── src/
│       ├── include/
│       └── launch/
│
├── agent_interface/
│   ├── agent_robot_client/              # ROS2 client wrapper
│   └── agent_tools/                     # LLM tool definitions (pure Python)
│
├── crl_paper_1_bringup/                 # System launch files
│   ├── launch/
│   │   ├── robot1_system.launch.py
│   │   ├── robot2_system.launch.py
│   │   └── perception_stack.launch.py
│   └── config/
│       └── system_params.yaml
│
└── README.md
```