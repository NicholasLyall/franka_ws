# MTCPullCube - Usage Guide

## Overview

The `mtc_pull_cube_server` is a ROS 2 action server that accepts a detected
handle pose and pull distance bounds via an `MTCPullCube` goal, then executes
an MTC pull pipeline.

Pipeline (high level):
1. Setup dynamic planning scene for target handle (`target_cube`).
2. Open gripper.
3. Approach and align for grasp.
4. Close gripper on handle.
5. Pull along hand-frame `-Z` using goal min/max pull distances.
6. Open gripper to release handle.
7. Detach/replace object in scene as `pulled_cube`.
8. Retreat along hand-frame `-Z` and return to `"ready"`.
9. Cleanup temporary collision objects.

The server performs planning and execution only. Perception and world-frame
transforming are handled by the caller.

---

## Frame Conventions

For `cube_pose` in the `world` frame:
- Cube `+Z`: points away from drawer front (normal direction).
- Cube `+Y`: points through handle opening (finger alignment axis).
- Cube `+X`: along handle length.

The pull and retreat directions are both hand-frame `-Z`.

---

## Prerequisites

- ROS 2 Humble (or compatible) with MoveIt 2
- MoveIt Task Constructor (`moveit_task_constructor_core`)
- Franka ROS 2 packages (`franka_ros2`, `franka_msgs`, `franka_description`, `franka_fr3_moveit_config`)
- FR3 robot setup or fake hardware launch configuration

---

## Build

```bash
cd /path/to/franka_kinect_ws

colcon build --packages-select mtc_executor_interfaces mtc_executor_servers \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

Verify interface:

```bash
ros2 interface show mtc_executor_interfaces/action/MTCPullCube
```

Expected interface:

```text
geometry_msgs/PoseStamped cube_pose
float32 cube_size
float32 min_pull_distance
float32 max_pull_distance
---
bool success
string error_message
---
string status
```

---

## Running

### Terminal 1 - Launch MoveIt and robot stack

Real robot:

```bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py robot_ip:=$FRANKA_IP
```

Fake hardware:

```bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py \
  robot_ip:=dont-care use_fake_hardware:=true
```

### Terminal 2 - Launch pull action server

```bash
source install/setup.bash
ros2 launch mtc_executor_servers mtc_pull_cube_server.launch.py
```

### Terminal 3 - Send a pull goal

```bash
source install/setup.bash
ros2 action send_goal /mtc_pull_cube mtc_executor_interfaces/action/MTCPullCube "{
  cube_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.50, y: 0.30, z: 0.15},
      orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}
    }
  },
  cube_size: 0.02,
  min_pull_distance: 0.15,
  max_pull_distance: 0.20
}"
```

---

## Action Interface

### Goal

| Field | Type | Description |
|---|---|---|
| `cube_pose` | `geometry_msgs/PoseStamped` | Handle grasp pose in `world` frame. `header.frame_id` must be `"world"`. |
| `cube_size` | `float32` | Collision proxy width used for grasp width and object dimensions. |
| `min_pull_distance` | `float32` | Minimum pull distance in meters. Must be > 0. |
| `max_pull_distance` | `float32` | Maximum pull distance in meters. Must be > 0 and >= min. |

### Result

| Field | Type | Description |
|---|---|---|
| `success` | `bool` | `true` when pull + retreat complete successfully. |
| `error_message` | `string` | Failure reason, empty on success. |

### Feedback

| Field | Type | Description |
|---|---|---|
| `status` | `string` | Current execution status. |

Feedback statuses used by the server:
1. `setting_up_planning_scene`
2. `opening_gripper`
3. `executing_prepare_task`
4. `closing_gripper`
5. `executing_pull_task`
6. `opening_gripper_release`
7. `detaching_cube`
8. `executing_retreat_task`
9. `final_cleanup`

---

## Behavior Notes

- Frame requirement: goals are rejected unless `cube_pose.header.frame_id == "world"`.
- Goal validation:
  - `cube_size > 0`
  - `min_pull_distance > 0`
  - `max_pull_distance > 0`
  - `min_pull_distance <= max_pull_distance`
  - quaternion must be valid (non-zero norm)
- Concurrency: only one goal executes at a time; additional goals are rejected.
- Cancel handling: cancel requests are rejected.
- Static scene setup: static obstacles are added once at startup via `setupStaticObstacles()`.
- Recovery behavior on failure:
  - server attempts gripper open
  - server attempts return to `"ready"`
  - dynamic objects (`target_cube`, `pulled_cube`) are cleaned up

