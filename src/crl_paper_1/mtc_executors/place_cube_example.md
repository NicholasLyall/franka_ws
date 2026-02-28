# MTCPlaceCube — Usage Guide

## Overview

The `mtc_place_cube_server` is a ROS 2 action server that accepts a place pose and
cube side length via an `MTCPlaceCube` goal and executes an MTC place pipeline.

Precondition: the cube is already gripped by the robot when this action is called.

Pipeline (high level):
1. Add cube as attached collision object in the gripper.
2. Move to an approach pose above the target place location.
3. Descend with a Cartesian approach motion.
4. Open gripper to release the cube.
5. Detach cube and add placed cube to world collision scene.
6. Retreat upward and return to `"ready"`.
7. Cleanup temporary cube collision objects.

The server performs planning and execution only. Perception and frame transforms
into world are handled by the caller.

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
ros2 interface show mtc_executor_interfaces/action/MTCPlaceCube
```

Expected interface:

```text
geometry_msgs/PoseStamped cube_place_pose
float32 side_length
---
bool success
string error_message
---
string status
```

---

## Running

### Terminal 1 — Launch MoveIt and robot stack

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

### Terminal 2 — Launch place action server

```bash
source install/setup.bash
ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py
```

### Terminal 3 — Send a place goal

```bash
source install/setup.bash
ros2 action send_goal /mtc_place_cube mtc_executor_interfaces/action/MTCPlaceCube "{
  cube_place_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.55, y: 0.00, z: 0.20},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  },
  side_length: 0.04
}"
```

---

## Action Interface

### Goal

| Field | Type | Description |
|---|---|---|
| `cube_place_pose` | `geometry_msgs/PoseStamped` | Place pose in `world` frame. `header.frame_id` must be `"world"`. |
| `side_length` | `float32` | Cube side length in meters. |

### Result

| Field | Type | Description |
|---|---|---|
| `success` | `bool` | `true` on successful place and return to ready. |
| `error_message` | `string` | Failure reason, empty on success. |

### Feedback

| Field | Type | Description |
|---|---|---|
| `status` | `string` | Current execution status. |

Feedback statuses used by the server:
1. `attaching_cube`
2. `executing_transport_task`
3. `opening_gripper`
4. `detaching_cube`
5. `executing_retreat_task`

---

## Behavior Notes

- Frame requirement: goals are rejected unless `cube_place_pose.header.frame_id == "world"`.
- Concurrency: only one goal can execute at a time; concurrent goals are rejected.
- Cancel handling: cancel requests are rejected.
- Static scene setup: static obstacles are added at startup via `setupStaticObstacles()`.
- Scene lifecycle during goal:
  - Cube is attached as `target_cube` before transport.
  - After release, cube is detached and re-added as `placed_cube`.
  - Cleanup removes `target_cube` / `placed_cube` objects.
- Recovery behavior on failure:
  - If failure happens before gripper opens, cube remains physically gripped.
  - If failure happens after gripper opens, cube is no longer gripped.
  - In both cases, server attempts recovery by returning to `"ready"`.

---

## Manual Validation Scenarios

1. Interface validation:
   - `ros2 interface show mtc_executor_interfaces/action/MTCPlaceCube`
2. Launch validation:
   - `ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py`
3. Smoke test:
   - Send one valid goal and verify `success=true` on result.
4. Failure checks:
   - Send goal with non-`world` frame and confirm immediate rejection.
   - Send second goal while first is active and confirm rejection.
   - Attempt cancel and confirm cancel rejection.
