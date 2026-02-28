# PickPlaceCylinder — Usage Guide

## Overview

The `pick_place_cylinder_server` is a ROS 2 action server that accepts a cylinder pose,
radius, and height via a `PickPlaceCylinder` goal and executes a full MTC pick-and-place
pipeline to grasp and transport the cylinder to a configurable place pose.

**Perception is handled externally.** This node only performs motion planning and
execution. The caller is responsible for providing the object pose in the world frame.

---

## Directory Structure

```
mtc_executors/
├── mtc_executor_interfaces/          # Action message definitions
│   ├── action/PickPlaceCylinder.action
│   ├── CMakeLists.txt
│   └── package.xml
└── mtc_executor_servers/         # C++ action server
    ├── src/pick_place_cylinder_server.cpp
    ├── launch/
    │   ├── moveit.launch.py          # MoveIt + hardware stack
    │   └── pick_place_cylinder_server.launch.py
    ├── CMakeLists.txt
    ├── package.xml
    └── pick_place_example.md         # (this file)
```

---

## Prerequisites

- ROS 2 Humble (or compatible) with MoveIt 2 installed
- MoveIt Task Constructor (`moveit_task_constructor_core`)
- Franka ROS 2 packages (`franka_ros2`, `franka_msgs`, `franka_description`, `franka_fr3_moveit_config`)
- A Franka FR3 robot connected and configured, OR `use_fake_hardware:=true` for simulation

---

## Build

Build the interface package first (it must exist before the server compiles):

```bash
cd /path/to/franka_kinect_ws

colcon build --packages-select mtc_executor_interfaces --symlink-install   --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --packages-select mtc_executor_servers --symlink-install   --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

Or build both in one command (colcon resolves the dependency order automatically):

```bash
colcon build --packages-select mtc_executor_interfaces mtc_executor_servers  --symlink-install   --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash 
```

Verify the action type is available:

```bash
ros2 interface show mtc_executor_interfaces/action/PickPlaceCylinder
```

Expected output:

```
geometry_msgs/PoseStamped target_pose
float64 radius
float64 height
---
bool success
string error_message
---
string current_stage
```

---

## Running

### Terminal 1 — Launch MoveIt and hardware stack

**Real robot:**

```bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py robot_ip:=$FRANKA_IP load_gripper:=true use_fake_hardware:=false fake_sensor_commands:=false
```

**Fake hardware (simulation):**

```bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py \
  robot_ip:=dont-care \
  use_fake_hardware:=true
```

### Terminal 2 — Launch action server

```bash
source install/setup.bash
ros2 launch mtc_executor_servers pick_place_cylinder_server.launch.py
```

Optional arguments to override defaults:

```bash
ros2 launch mtc_executor_servers pick_place_cylinder_server.launch.py \
  "place_pose.position.x:=0.5" \
  "place_pose.position.y:=0.25" \
  "place_pose.position.z:=0.2"
```

### Terminal 3 — Send a goal

Default cylinder (matches demo defaults — object on table1):

```bash
source install/setup.bash
ros2 action send_goal /pick_place_cylinder \
  mtc_executor_interfaces/action/PickPlaceCylinder \
  "{
    target_pose: {
      header: {frame_id: 'world'},
      pose: {
        position: {x: 0.5, y: -0.25, z: 0.2},
        orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
      }
    },
    radius: 0.02,
    height: 0.1
  }"
```

Custom cylinder position:

```bash
ros2 action send_goal /pick_place_cylinder \
  mtc_executor_interfaces/action/PickPlaceCylinder \
  "{
    target_pose: {
      header: {frame_id: 'world'},
      pose: {
        position: {x: 0.45, y: -0.20, z: 0.15},
        orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
      }
    },
    radius: 0.025,
    height: 0.12
  }"
```

### Terminal 4 - World Frame

Publish a static world->base frame (example):

```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 1 world base
```
---

## Action Interface

### Goal Fields

| Field | Type | Description |
|-------|------|-------------|
| `target_pose` | `geometry_msgs/PoseStamped` | Pose of the cylinder center in the world frame. `header.frame_id` **must** be `"world"`. |
| `radius` | `float64` | Cylinder radius in meters (e.g., 0.02). |
| `height` | `float64` | Cylinder height in meters (e.g., 0.1). |

### Result Fields

| Field | Type | Description |
|-------|------|-------------|
| `success` | `bool` | `true` if the full pick-and-place completed successfully. |
| `error_message` | `string` | Human-readable description of the failure, or empty on success. |

### Feedback Fields

| Field | Type | Description |
|-------|------|-------------|
| `current_stage` | `string` | Name of the currently executing stage. |

Possible feedback values (in order):
1. `setting_up_planning_scene`
2. `opening_gripper`
3. `executing_prepare_task`
4. `closing_gripper`
5. `executing_transport_task`
6. `opening_gripper_at_place`
7. `executing_finish_task`

---

## Configurable Parameters

All parameters can be set via the launch file or overridden at the command line.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `arm_group` | `fr3_arm` | MoveIt arm planning group |
| `eef_group` | `fr3_hand` | MoveIt end-effector group |
| `ik_frame` | `fr3_hand` | IK solver frame |
| `place_pose.position.x` | `0.5` | World-frame place position X |
| `place_pose.position.y` | `0.25` | World-frame place position Y |
| `place_pose.position.z` | `0.2` | World-frame place position Z |
| `place_pose.orientation.x` | `0.0` | World-frame place orientation X |
| `place_pose.orientation.y` | `0.0` | World-frame place orientation Y |
| `place_pose.orientation.z` | `0.0` | World-frame place orientation Z |
| `place_pose.orientation.w` | `1.0` | World-frame place orientation W |

---

## Behavior Notes

- **Frame requirement:** `target_pose.header.frame_id` must be `"world"`. Any other frame
  causes the goal to be immediately rejected. The caller is responsible for transforming
  poses into the world frame before sending the goal.

- **One goal at a time:** Only one goal can be active at a time. Additional goals are
  rejected while an existing goal is in progress.

- **Cancel not supported:** Cancel requests are rejected. Wait for the current goal to
  complete before sending a new one.

- **Planning scene:** Static obstacles (table1, table2, box_left, box_right) are added
  once when the server starts. The `target_cylinder` collision object is added at the
  start of each goal and removed at the end (success or failure). The action is safe
  to call repeatedly with different cylinder poses.

- **Collision object ID:** The cylinder is always registered as `"target_cylinder"` in
  the MoveIt planning scene. Do not add a collision object with this ID from an external
  node while the action server is running.

---

## Architectural Notes

This package is a reference example for a skill-based robot architecture where:

- Each MTC pipeline is its own ROS 2 action server.
- Perception is handled by a separate node that transforms detections into world-frame
  poses and sends action goals.
- Static scene geometry (tables, walls) can be managed by a dedicated scene manager node.
- Each skill only adds and removes its own target object (`target_cylinder`).

Future skills follow the same pattern: create a new action definition in
`mtc_executor_interfaces` and a new server in `mtc_executor_servers`.
