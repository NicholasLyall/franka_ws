# MTC Pick-Cube: FR3 vs Panda Comparison

This document explains every change made when porting `mtc_pick_cube_server.cpp`
from the original FR3 codebase to the Panda. It is intended for both internal
reference and for sharing with the original author.

---

## Quick Answer: Can You Use Friend's MTC With Just a Config Change?

**No.** Minimum changes: ~65 lines across 9 files. The blockers are:

- Gripper namespace is hardcoded in C++ source (not a ROS parameter)
- 7 Panda-specific collision/geometry fixes in `createPrepareTask()` have no config equivalent
- `world_tf` publisher required in MoveIt launch (Panda URDF doesn't define world=link0)
- IK solver frame change is a code-level fix (the KDL chain tip differs)

---

## Diff Table: FR3 → Panda

| Area | Friend (FR3) | User (Panda) | Necessary? | Reason |
|------|-------------|-------------|-----------|--------|
| Gripper namespace | `/fr3_gripper/` | `/panda_gripper/` | **Yes** | Different robot families; hardcoded in C++ |
| Arm group param | `fr3_arm` | `panda_arm` | **Yes** | Different SRDF group names |
| EEF group param | `fr3_hand` | `hand` | **Yes** | Panda SRDF names EEF group `hand`, not `panda_hand` |
| IK frame param | `fr3_hand_tcp` | `panda_hand_tcp` | **Yes (naming)** | Same TCP concept, different link name |
| Approach IK solver frame | `fr3_hand_tcp` | `panda_link8` | **Yes** | See §KDL below |
| `kinematics_solver_timeout` | ~0.05s (default) | 0.5s | **Yes** | See §Timeout below |
| `ComputeIK ignore_collisions` | not needed | `true` | **Yes (geometry)** | See §Geometry below |
| `MoveRelative` approach `ignore_collisions` | not needed | `true` | **Yes (geometry)** | See §Geometry below |
| Stage order: approach AFTER ComputeIK | not needed | moved last in SerialContainer | **Yes** | See §StageOrder below |
| `setMinMaxDistance` | ~0.05–0.15m | 0.03–0.15m | **Yes (geometry)** | See §Geometry below |
| `ModifyPlanningScene` at task level (before Connect) | not needed | added | **Yes (geometry)** | See §Geometry below |
| `addTargetCube()` AFTER `createPrepareTask()` + 300ms sleep | not needed | needed | **Yes** | See §PSM below |
| `world_tf` publisher in `moveit.launch.py` | not needed | added | **Yes** | See §WorldTF below |
| `touch_links` for attach (arm+hand) | hand only | arm+hand | **Yes (geometry)** | See §Attach below |

---

## Detailed Explanations

### §KDL — IK Solver Frame: `fr3_hand_tcp` → `panda_link8`

KDL solves IK by iterating along the kinematic chain from root to **tip**.
The tip is set in `kinematics.yaml` (`kinematics_solver_ik_links`).

For `panda_arm`, the KDL chain terminates at `panda_link8`.
`panda_hand_tcp` is a child of `panda_link8` via a fixed joint (yaw-offset + Z-translation only).

When `ComputeIK` and `MoveRelative` set their IK frame to `panda_hand_tcp`, KDL is asked
to solve for a frame it cannot reach directly — it solves for `panda_link8` internally, then
the fixed offset to `panda_hand_tcp` accumulates systematic error. In testing this produced
~0.73m IK residuals and near-zero success rates.

**Fix:** use `panda_link8` as the IK solver frame for both ComputeIK and MoveRelative.
Because the fixed joint between `panda_link8` and `panda_hand_tcp` is a pure yaw-rotation
plus a Z-translation, the approach direction (world -Z descent) is unchanged.

`fr3_arm` may have a different chain topology or the KDL tip may coincide with
`fr3_hand_tcp`, making the issue absent.

---

### §Timeout — `kinematics_solver_timeout`: 0.05s → 0.5s

At the workspace positions used for picking (z ≈ 0.5m from panda_link0, arm extended
horizontally), the Panda's elbow is near a joint limit. KDL's Jacobian-based IK
requires more Newton-Raphson iterations to converge from an arbitrary seed.

The default 50ms timeout races with convergence (~100ms observed). Raising to 500ms
eliminates IK timeout failures without degrading task planning speed in practice.

Changed in `kinematics.yaml` (symlinked; no rebuild required after edit).

FR3 operates in a different elbow configuration at equivalent tabletop heights,
likely requiring fewer iterations.

---

### §Geometry — Collision/Distance Fixes (Panda-specific)

**1. `ComputeIK ignore_collisions=true`**
At the grasp pose (hand at cube center), `panda_hand` palm overlaps the 4cm cube's
bounding box. MTC's ComputeIK rejects any IK solution where the robot collides with
the environment unless `ignore_collisions=true`. FR3 may have slightly different wrist
geometry that avoids this overlap.

**2. `MoveRelative approach ignore_collisions=true`**
CartesianPath uses backward propagation from the grasp state as the seed. The grasp
state has the hand inside the cube. Without `ignore_collisions=true`, backward prop
cannot start (the seed state itself is in collision).

**3. `setMinMaxDistance(0.03, 0.15)` (was 0.05+)**
Panda joint limits cap the achievable Cartesian approach path at z ≈ 0.5m to ~3.97cm.
A 5cm minimum is unreachable → `fraction=0.0` → planning failure. Lowering to 3cm
allows the full achievable path to be accepted.

**4. `ModifyPlanningScene` at task level before `Connect`**
At the 3.97cm approach distance, the finger links still span the cube's bounding box
in the pre-approach configuration (arm is above cube but fingers reach down to cube
height). OMPL's `Connect` stage evaluates its goal state against the unmodified scene
and gets `GOAL_STATE_INVALID`. Adding `allowCollisions(hand, cube)` at task level
(outside the SerialContainer, before Connect) gives OMPL a valid goal state.
FR3 presumably achieves longer approach distances where fingers clear the cube.

---

### §StageOrder — Approach Stage After ComputeIK

In v1 (and in the original FR3 code if structured similarly), all stages in the
SerialContainer were: `ComputeIK → ModifyPlanningScene → MoveRelative`.

CartesianPath uses **backward propagation**: it starts from the stage's END state
(the grasp config solved by ComputeIK) and plans backward. If `MoveRelative` is before
`ComputeIK`, the backward start state is the CurrentState (arm at "ready"), which
gives `fraction=0.0` consistently.

Placing `MoveRelative` LAST ensures CartesianPath has access to the solved grasp
joint configuration as its backward-propagation seed.

---

### §PSM — `addTargetCube()` After `createPrepareTask()` + 300ms Sleep

MTC creates an internal `PlanningSceneMonitor` during `task.init()`. This PSM
subscribes to `/monitored_planning_scene` at init time.

If the cube is added to the scene BEFORE the task is created, the PSM misses the
initial ADD diff and sees an empty scene. `GenerateGraspPose` then has no object
to generate a pose for → planning fails immediately.

Adding the cube AFTER `task.init()` (and sleeping 300ms) ensures the PSM receives
the scene update before planning begins. This is a ROS timing issue, not a
robot-specific problem, but was triggered here because the FR3 version may have
had different ordering or used a persistent scene monitor.

---

### §WorldTF — `world_tf` Publisher in `moveit.launch.py`

Panda's URDF defines `panda_link0` as the root. MoveIt and MTC collision objects
use frame `world`. Without an explicit identity TF `panda_link0 → world`, MTC
cannot resolve object poses in the world frame.

FR3 config likely defines `world = fr3_link0` internally, making this unnecessary.

Fix: added a `static_transform_publisher` node in `moveit.launch.py` publishing
identity from `panda_link0` to `world`.

---

### §Attach — `touch_links` for Attach: hand → arm+hand

After `closeGripper()`, `attachObject("target_cube", hand_frame)` is called inside
an MTC `ModifyPlanningScene` stage. MTC checks the cost of the scene after attachment.

At the Panda's grasp configuration (arm extended low, elbow bent), `panda_link7`
overlaps the cube bounding box. With only hand links in `touch_links`, the arm-cube
collision gives infinite cost → attach fails.

Fix: include all arm group link names in the allowed-collision set before the attach stage.

---

## File Change Summary

| File | Change Type | Lines Changed |
|------|------------|--------------|
| `mtc_pick_cube_server.cpp` | source port + 8 fixes | ~65 |
| `moveit.launch.py` | added world_tf publisher + FR3→Panda configs | ~20 |
| `mtc_pick_cube_server.launch.py` | FR3→Panda params | ~10 |
| `mtc_pick_cube_server.launch.py` | `ik_frame panda_hand_tcp` | ~1 |
| `panda_arm.xacro` | added "ready" named state | ~8 |
| `kinematics.yaml` | solver timeout 0.05→0.5s | ~1 |
| `panda_controllers.yaml` | controller names | ~5 |
| `panda_arm_platform.urdf.xacro` | URDF path | ~2 |
| `panda_arm_platform.srdf.xacro` | SRDF path | ~2 |

Total: ~114 lines across 9 files.

---

## v1 vs v2 Pick Server

See `mtc_pick_cube_v2_server.cpp` for the v2 implementation. Key differences from v1:

| Feature | v1 | v2 |
|---------|----|----|
| Recovery on failure | Only after gripper-close failure | On EVERY failure path (embedded in `abort` lambda) |
| Recovery planner | `JointInterpolationPlanner` | `PipelinePlanner` (OMPL) — handles arbitrary mid-pick configs |
| Approach style | OMPL to ~4cm above cube, backward CartesianPath pre-grasp | OMPL to 15cm overhead pre-grasp, then Cartesian descend 15cm |
| Approach direction | Implicit (backward prop from grasp) | Explicit (world -Z, configurable `pre_grasp_height`) |
| `ignore_collisions` on ComputeIK | `true` (hand in cube at grasp) | Not needed (pre-grasp is 15cm above cube) |
| `pre_grasp_height` parameter | n/a | 0.15m default, exposed in launch file |
