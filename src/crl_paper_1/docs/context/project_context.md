# CRL Paper 1 - Project Context

## Project Background

This project implements a robotic interface for a research paper involving multi-robot collaborative manipulation. PhD students have developed an AI agent that selects actions in simulation and need a real robot implementation.

### Goal
Provide a semi-autonomous robot implementation that works "a couple times" for paper demonstration. Does not need to be robust or succeed often.

### Constraints
- Two Franka FR3 robots operating in shared workspace
- Robots move sequentially (never simultaneously) - agent code ensures this
- Actions must be triggered by an AI agent using LLM function calling
- No access to agent code yet, but we know it lacks ROS2 wrapper

### Required Actions
1. **Pick Cube** - Pick up colored cube, return to home
2. **Open Drawer** - Grasp and pull drawer handle, return to home
3. **Place Cube in Drawer** - Place held cube into drawer, return to home
4. **Close Drawer** - Push drawer closed, return to home

### Example Workflow
Robot 1 picks cube → waits → Robot 2 opens drawer → waits → Robot 1 places cube → waits → Robot 2 closes drawer

### Equipment
- Franka FR3 robots with parallel grippers
- Azure Kinect RGBD cameras (calibrated)
- 4cm colored cubes
- Drawer with handle
- Ubuntu 22.04 RT kernel, ROS2 Humble, MoveIt2

### Existing Resources
- Camera drivers and hand-eye calibration
- MoveIt Task Constructor (MTC) pick-and-place demo
- GroundingDINO + SAM2 object detection pipeline (converts language description + RGB/depth → cropped point cloud)
- Cube pose estimation code (functional but not robust)

## Architecture Overview

The system is divided into components that run on two computers:
- **Robot Computer (C++)**: MTC executors, franka_ros2, MoveIt2
- **Workstation Computer (Python + GPU)**: Robot manager, perception, agent interface

## Key Components

### Interfaces
All ROS2 message/action definitions live here:
- **object_pointcloud_msgs**: Service definitions for object detection
- **robot_manager_msgs**: High-level action definitions the agent calls (PickCube, OpenDrawer, etc.)
- **mtc_executor_msgs**: Low-level action definitions for MTC execution

### Perception
Handles all vision and object detection:
- **object_pointcloud_server**: ROS2 service node that takes language description and returns cropped point cloud using GroundingDINO/SAM2
- **perception_logic**: Python package with action-specific perception (cube pose estimation, drawer handle detection)
- **perception_debug_tools**: Test nodes for visualization and debugging

### Robot Control
Orchestrates action execution:
- **robot_manager**: Python action server that receives high-level actions from agent, coordinates perception and MTC execution, manages robot state and planning scene, handles error recovery
- **mtc_executors**: C++ action servers that execute MTC pipelines for each action (pick, place, open, close drawer)

### Agent Interface
Connects AI agent to ROS2:
- **agent_robot_client**: ROS2 action client wrapper for Python
- **agent_tools**: Pure Python package defining LLM tool/function definitions (no ROS dependencies)

### System Bringup
- **crl_paper_1_bringup**: Launch files and configs for system deployment

## Control Flow

```
AI Agent → agent_tools (function call) 
  → agent_robot_client (ROS2 action client)
    → robot_manager (action server, orchestrates)
      → object_pointcloud_server (get point cloud)
      → perception_logic (process into pose/grasp info)
      → mtc_executors (execute motion)
    → robot_manager (returns result to agent)
```

## State Management

Robot manager maintains:
- Home position
- Gripper state (open/closed/holding object)
- Planning scene state (attached objects, collision objects)
- Current action status

## Multi-Robot Considerations

- Each robot has its own robot_manager instance
- Robots share planning scene information (other robot as obstacle)
- Agent code ensures sequential execution (no collision avoidance needed in our code)
