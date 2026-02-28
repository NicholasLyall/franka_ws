# PickCube — Usage Guide

## Overview

The `mtc_pick_cube_server` is a ROS 2 action server that accepts a cube pose and side
length via a `PickCube` goal and executes an MTC pick pipeline:

1. Opens gripper (drops any previously held object).
2. Approaches the cube from above along its local +Z axis.
3. Descends along the cube's local −Z axis to the grasp position.
4. Closes gripper.
5. Lifts back along the cube's local +Z axis.
6. Returns to the `"ready"` named configuration.

The robot ends at `"ready"` while physically holding the cube. The cube is removed
from the MoveIt planning scene at action end (success or failure); it remains in
the gripper until the next call opens the gripper.

**Perception is handled externally.** This node performs motion planning and execution
only. The caller provides the cube pose in the `"world"` frame.

---

## Approach Axis Convention

The approach and lift directions are derived from the **cube's own orientation**:

- **Descent (approach):** along cube local −Z
- **Lift:** along cube local +Z

This means the approach is "top-down" when the cube's Z axis is aligned with the
world Z axis (i.e., `orientation.w = 1.0`). To achieve a **side pick**, set
`target_pose.orientation` so that the cube's +Z points in the desired approach direction.

---

## Directory Structure

```
mtc_executors/
├── pick_cube_example.md              # (this file)
├── mtc_executor_interfaces/
│   └── action/
│       ├── PickPlaceCylinder.action
│       └── PickCube.action           # goal: target_pose + side_length
└── mtc_executor_servers/
    ├── src/mtc_pick_cube_server.cpp
    ├── launch/
    │   ├── moveit.launch.py
    │   └── mtc_pick_cube_server.launch.py
    └── pick_place_example.md
```

---

## Prerequisites

- ROS 2 Humble (or compatible) with MoveIt 2 installed
- MoveIt Task Constructor (`moveit_task_constructor_core`)
- Franka ROS 2 packages (`franka_ros2`, `franka_msgs`, `franka_description`, `franka_fr3_moveit_config`)
- A Franka FR3 robot connected and configured, OR `use_fake_hardware:=true` for simulation

---

## Build

```bash
cd /path/to/franka_kinect_ws

colcon build --packages-select mtc_executor_interfaces mtc_executor_servers \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

Verify the action type is available:

```bash
ros2 interface show mtc_executor_interfaces/action/PickCube
```

Expected output:

```
geometry_msgs/PoseStamped target_pose
float64 side_length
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
ros2 launch mtc_executor_servers moveit.launch.py robot_ip:=$FRANKA_IP
```

**Fake hardware (simulation):**

```bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py \
  robot_ip:=dont-care use_fake_hardware:=true
```

### Terminal 2 — Launch action server

```bash
source install/setup.bash
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py
```

### Terminal 3 — Send a goal

Default top-down pick:

```bash
source install/setup.bash
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube "{
  target_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.5, y: 0.0, z: 0.2},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  },
  side_length: 0.04
}"
```

Custom cube on table1 (y = −0.25, same as cylinder demo pick position):

```bash
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube "{
  target_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.5, y: -0.25, z: 0.2},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  },
  side_length: 0.04
}"
```

---

## Action Interface

### Goal Fields

| Field | Type | Description |
|-------|------|-------------|
| `target_pose` | `geometry_msgs/PoseStamped` | Pose of the cube **center** in the world frame. `header.frame_id` **must** be `"world"`. |
| `side_length` | `float64` | Cube side length in meters (e.g., 0.04 for a 4 cm cube). |

### Result Fields

| Field | Type | Description |
|-------|------|-------------|
| `success` | `bool` | `true` if pick completed successfully (robot at ready, holding cube). |
| `error_message` | `string` | Human-readable failure description, or empty on success. |

### Feedback Fields

| Field | Type | Description |
|-------|------|-------------|
| `current_stage` | `string` | Currently executing stage name. |

Feedback sequence:
1. `setting_up_planning_scene`
2. `opening_gripper`
3. `executing_prepare_task`
4. `closing_gripper`
5. `executing_lift_return_task`

---

## Configurable Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `arm_group` | `fr3_arm` | MoveIt arm planning group |
| `eef_group` | `fr3_hand` | MoveIt end-effector group |
| `ik_frame` | `fr3_hand` | IK solver frame |

---

## Behavior Notes

- **Frame requirement:** `target_pose.header.frame_id` must be `"world"`. Any other
  frame causes the goal to be immediately rejected. The caller is responsible for
  transforming poses into the world frame.

- **One goal at a time:** Additional goals are rejected while one is active.

- **Cancel not supported:** Cancel requests are rejected.

- **Planning scene lifecycle:**
  - Static obstacles (table1, table2, box_left, box_right) are added once at startup.
  - `target_cube` is added at the start of each goal and removed at the end
    (success or failure), including detaching if it was attached to the EEF.

- **Held object on next call:** After a successful pick the robot physically holds
  the cube (no place action is performed). The next call to `PickCube` will open the
  gripper at step 2, releasing whatever is currently held, before grasping the new target.

- **Approach direction:** Controlled by `target_pose.orientation`. With identity
  orientation the approach is top-down (cube +Z = world +Z). Rotate the cube pose to
  achieve side or angled picks.

---

## Architectural Notes

This server is a second reference example in the skill-based architecture:

- `PickPlaceCylinder` — pick a cylinder, place it, and retreat.
- `PickCube` — pick a cube and return home (holding it).

Both servers follow identical patterns for action callbacks, threading, gripper control,
and planning scene helpers. Future skills add a new action file to `mtc_executor_interfaces`
and a new server to `mtc_executor_servers`.
