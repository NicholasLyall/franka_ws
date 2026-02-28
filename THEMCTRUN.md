# The MTC Pick Cube Debugging Story

Franka Panda robot, ROS2 Humble, MoveIt Task Constructor.
A friend's FR3 codebase was adapted for the Panda. What followed was a long chain of failures,
each one revealing the next. This document tells the full story and gives all the terminal
commands needed to run the system.

---

## The Goal

Use MoveIt Task Constructor (MTC) to plan and execute a pick-and-place task:
1. Move the arm from "ready" pose to above a cube
2. Descend and grasp the cube
3. Lift the cube and return to "ready"

The cube position is given as an action goal (x, y, z in world frame).

---

## Terminal Commands (every session)

**Terminal 1 — MoveIt + move_group (start this first, wait for it to fully load):**
```bash
ros2 launch mtc_executor_servers moveit.launch.py robot_ip:=192.168.1.162 load_gripper:=true
```

**Terminal 2 — MTC pick server (start after Terminal 1 is ready):**
```bash
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py robot_ip:=192.168.1.162
```

**Terminal 3 — Send a pick goal:**
```bash
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube \
  "{target_pose: {header: {frame_id: 'world'}, pose: {position: {x: 0.577, y: -0.236, z: 0.032}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, side_length: 0.04}"
```
Replace x, y, z with the actual cube position (see "Finding the cube position" below).

**Build after any code change:**
```bash
cd /home/wah-hoo-wa/franka_ws
mv src/crl_paper_1/COLCON_IGNORE src/crl_paper_1/COLCON_IGNORE.bak
source install/setup.bash && colcon build --packages-select mtc_executor_servers --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
mv src/crl_paper_1/COLCON_IGNORE.bak src/crl_paper_1/COLCON_IGNORE
```
Then restart Terminal 2 before sending a new goal.

---

## Finding the Cube Position

1. In Terminal 1 (MoveIt running), press and hold the robot's freedrive button (pink mode)
2. Move the gripper to the grasp position over the cube
3. In Terminal 3, read the TCP pose:
   ```bash
   ros2 run tf2_ros tf2_echo world panda_hand_tcp
   ```
4. Note the Translation: [x, y, z] — use those x, y values and that z value as the cube center
5. Release the button, let the robot settle back to "ready"
6. Send the goal with those coordinates

---

## The Debugging Journey (in order)

### Problem 0: OMPL pipeline not loading
**Symptom:** Planning fails in ~8ms — too fast for OMPL to do anything.
**Cause:** The MTC launch file was passing `'ompl'` as the pipeline config key, but
MoveIt in this workspace uses `'move_group'` as the key.
**Fix:** Changed pipeline config key from `'ompl'` to `'move_group'` in
`mtc_pick_cube_server.launch.py`.

---

### Problem 1: Cube not in planning scene when task runs
**Symptom:** MTC couldn't find "target_cube" in the planning scene.
**Cause:** `addTargetCube()` was called BEFORE `createPrepareTask()`. The MTC task creates
its own internal PlanningSceneMonitor on construction. If the cube is added before the PSM
subscribes, the PSM misses the scene update.
**Fix:** Moved `addTargetCube()` to AFTER `createPrepareTask()`, with a 300ms sleep to let
the PSM receive the update.

---

### Problem 2: ComputeIK rejecting all solutions (cost = inf)
**Symptom:** `new solution #3 (grasp pose IK): inf eef in collision: panda_hand - target_cube`
**Cause:** At the grasp pose the hand overlaps the cube (this is normal — you're grasping it).
But the `ModifyPlanningScene` that allows this collision comes AFTER ComputeIK in the stage
order, so ComputeIK evaluated the IK solutions against a scene that still forbids the collision
and rejected them all.
**Fix:** Added `wrapper->properties().set("ignore_collisions", true)` to the ComputeIK wrapper.

---

### Problem 3: CartesianPath approach fraction = 0.0
**Symptom:** ComputeIK now found 26 solutions but CartesianPath returned fraction=0.0 immediately.
**Cause:** CartesianPath's backward propagation starts from the grasp state (hand inside cube).
Without collision allowance, it rejected the start state immediately.
**Fix:** Added `stage->properties().set("ignore_collisions", true)` to the MoveRelative
approach stage.

---

### Problem 4: IK pos_err jumped from 0.33m to 0.73m
**Symptom:** After fix 3, IK error got WORSE.
**Cause:** The approach stage was using `setIKFrame("panda_hand_tcp")`, but the KDL solver's
chain tip is `panda_link8`. Using panda_hand_tcp as the IK frame caused a frame mismatch
inside KDL, producing systematically wrong IK targets.
**Key SRDF fact:** EEF "hand" has `parent_link = panda_link8`. The fixed joint between
panda_link8 and panda_hand_tcp is yaw + Z-offset only — yaw does NOT change the Z axis
direction, so panda_link8 and panda_hand_tcp share the same Z axis.
**Fix:** Changed approach to `stage->setIKFrame("panda_link8")` and
`vec.header.frame_id = "panda_link8"`, `vec.vector.z = 1.0`.

Things tried that BROKE things (do not retry):
- `tip_link: panda_hand_tcp` in kinematics.yaml → made pos_err worse (0.33m → 0.73m)
- `kinematics_solver_ik_links: ["panda_link8", "panda_hand_tcp"]` → CRASHED RViz (segfault -11):
  "This kinematic solver does not support searchPositionIK with multiple poses"

---

### Problem 5: IK timeout racing with valid solution
**Symptom:** KDL found a valid solution (pos_err=0.000266m) but it took ~103ms and the
0.1s timeout fired just as the solution was found. Timeout discarded the valid solution.
**Log evidence:**
```
Result 0 after 91 iterations: [valid joint values]
pos err: 0.000266  rot err: 0.000532
IK timed out after 0.103345 > 0.1s and 135 attempts
CartesianPath: min_fraction not met. Achieved: 0.000000
```
**Fix:** Increased `kinematics_solver_timeout: 0.5` in
`src/franka_arm_ros2/franka_moveit_config/config/kinematics.yaml`.
This file is symlinked to the install directory — no rebuild needed, just restart move_group.

---

### Problem 6: CartesianPath still fraction=0.0 (real KDL failure)
**Symptom:** With 0.5s timeout, now getting 654 attempts, pos_err=0.14m, Result -2.
This is not a timeout race — KDL genuinely can't find a solution.
**Cause:** The approach stage was BEFORE GenerateGraspPose/ComputeIK in the SerialContainer.
CartesianPath's backward propagation had no valid grasp joint config to use as its IK seed.
It fell back to random seeds from CurrentState → consistently failed.

**THE KEY STRUCTURAL FIX — Stage ordering:**
Wrong order:
```
ModifyPlanningScene (pre-approach)
MoveRelative (approach)          ← CartesianPath had no grasp config seed
GenerateGraspPose + ComputeIK
ModifyPlanningScene (allow collision)
```
Correct order:
```
GenerateGraspPose + ComputeIK    ← IK solved first, grasp config known
ModifyPlanningScene (allow collision)
MoveRelative (approach)          ← CartesianPath now uses grasp config as seed
```
**Result:** fraction jumped from 0.0 to 0.264901 (3.97cm achieved).

---

### Problem 7: min_distance not reached (3.97cm < 5cm)
**Symptom:** `min_distance not reached (0.0397 < 0.05)`
**Cause:** The joint configuration at this grasp pose hits a joint limit at ~4cm along the
approach path. All 26 solutions hit the same ceiling.
**Fix:** Reduced `setMinMaxDistance(0.05, 0.15)` → `setMinMaxDistance(0.03, 0.15)`.
3.97cm > 3cm minimum → CartesianPath accepts the solution.

---

### Problem 8: GOAL_STATE_INVALID in Connect (OMPL)
**Symptom:** `new solution #42 (move to pick): inf GOAL_STATE_INVALID` — OMPL has 0 valid goal states.
**Cause:** The pre-approach position is only 3.97cm above the grasp. The panda_hand finger
bodies span ~7cm, so at 3.97cm above grasp, the fingers are STILL inside the cube's bounding
box. OMPL evaluates pre-approach states against the original planning scene (before any
ModifyPlanningScene inside the SerialContainer has run) — so it sees hand-cube collision
and rejects every candidate goal state.
**Fix:** Added a `ModifyPlanningScene` at the TASK LEVEL, before the Connect stage:
```cpp
// Allow hand-cube collision so OMPL (Connect) accepts pre-approach goal states
auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
    "allow collision (hand,target_cube) for connect");
stage->allowCollisions("target_cube", hand_links, true);
task.add(std::move(stage));
// THEN:
task.add(Connect stage);
```
**Result:** `prepare task planning succeeded with 5 solution(s)` → arm moves → `Goal reached, success!`

---

### Problem 9: Gripper hits the floor during approach
**Symptom:** Robot successfully grasped the cube but the gripper also physically hit the floor.
**Cause:** The approach direction was `+Z of panda_link8`. When the arm is extended forward
at a low angle (grasping near the floor), panda_link8 Z is not vertical. The CartesianPath
followed this tilted direction, causing the hand to dip below the grasp height during approach.
**Fix 1:** Changed approach direction from `panda_link8 +Z` to `world -Z` (straight down):
```cpp
vec.header.frame_id = "world";
vec.vector.z = -1.0;  // guaranteed vertical descent regardless of wrist angle
```
**Fix 2:** Added 4cm z-offset to the cube planning position so the grasp height has
clearance from the floor:
```cpp
auto adjusted_pose = goal->target_pose;
adjusted_pose.pose.position.z += 0.04;  // grasp 4cm above reported cube center
addTargetCube(adjusted_pose, goal->side_length);
```

---

### Problem 10: Table mesh collision with panda_hand at floor-level grasp
**Symptom:** `table colliding with panda_hand` — all IK solutions rejected.
**Cause:** The static "table" collision object had its top surface at z=0.0 exactly (the
physical floor). The panda_hand collision mesh extended slightly below the TCP frame
at floor-level grasp heights, clipping into the table mesh even though the physical robot
had clearance.
**Fix:** Lowered the table mesh center from z=-0.1 to z=-0.15, moving the top surface
from z=0.0 to z=-0.05 (5cm below physical floor). The collision model is now conservative
enough for floor-level grasps.
File: `src/crl_paper_1/mtc_executors/mtc_executor_servers/include/mtc_executor_servers/static_scene_setup.hpp`

---

### Problem 12: AttachObject cost=inf — target_cube colliding with panda_link7
**Symptom:** `new solution #2 (attach object): inf target_cube colliding with panda_link7`
The lift task fails immediately at the `attach object` stage.
**Cause:** At the floor-level grasp configuration (arm extended forward and low),
`panda_link7` (the last revolute link before the flange) is close enough to the cube
bounding box that when `attachObject("target_cube", "panda_hand_tcp")` runs, the collision
checker sees the cube overlapping with `panda_link7`. The lift task had no
`ModifyPlanningScene` to allow this — identical to the prepare task's "allow collision for
connect" problem (Problem 8), but at the attach stage instead.
**Fix:** Added `ModifyPlanningScene "allow collision (arm+hand, target_cube) for attach"`
immediately before the `attachObject` stage in `createLiftReturnTask()`. Allows all arm
and hand links to collide with `target_cube` before attachment.
```cpp
auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
    "allow collision (arm+hand, target_cube) for attach");
std::vector<std::string> links;
for (const auto & name : task.getRobotModel()
     ->getJointModelGroup(arm_group_name)->getLinkModelNamesWithCollisionGeometry())
  links.push_back(name);
for (const auto & name : task.getRobotModel()
     ->getJointModelGroup(eef_group_name_)->getLinkModelNamesWithCollisionGeometry())
  links.push_back(name);
stage->allowCollisions("target_cube", links, true);
task.add(std::move(stage));
```

---

### Problem 11: Robot drops the cube after grasping (lift fails)
**Symptom:** `Lift and return task failed` — gripper opened and dropped the cube.
**Cause 1:** The lift direction was `panda_hand_tcp -Z`, same tilted-wrist problem as the
approach direction. At a floor-level grasp configuration, this direction is not vertical.
**Cause 2:** When the lift task fails, `execute()` calls `openGripper()` as recovery — that's
what drops the cube.
**Fix:** Changed lift direction to `world +Z` (straight up):
```cpp
vec.header.frame_id = "world";
vec.vector.z = 1.0;  // lift straight up in world frame
```

---

## Final Working Pipeline (createPrepareTask)

```
CurrentState
  └── ModifyPlanningScene "allow collision (hand,target_cube) for connect"  ← task level
        └── Connect (OMPL, group=panda_arm, timeout=5s)
              └── SerialContainer "pick cube"
                    ├── GenerateGraspPose (angle_delta=2π, preGraspPose="open", object="target_cube")
                    │     └── ComputeIK (ik_frame=panda_hand_tcp, maxSolutions=8,
                    │                    grasp_frame_transform=180°X, ignore_collisions=true)
                    ├── ModifyPlanningScene "allow collision (hand,target_cube)"
                    └── MoveRelative "approach cube" (world frame -Z, 0.03–0.15m,
                                                      backward prop, ignore_collisions=true)
```

## Key Parameter Values

| Parameter | Value | File |
|-----------|-------|------|
| kinematics_solver_timeout | 0.5s | franka_moveit_config/config/kinematics.yaml |
| approach min_distance | 0.03m | mtc_pick_cube_server.cpp |
| approach direction | world -Z | mtc_pick_cube_server.cpp |
| lift direction | world +Z | mtc_pick_cube_server.cpp |
| cube z-offset (grasp height) | +0.04m | mtc_pick_cube_server.cpp |
| table mesh top | z=-0.05m | static_scene_setup.hpp |
| IK frame (approach) | panda_link8 | mtc_pick_cube_server.cpp |
| IK frame (grasp) | panda_hand_tcp | mtc_pick_cube_server.cpp |

## Things That BREAK Everything (do not retry)

- `tip_link: panda_hand_tcp` in kinematics.yaml → KDL pos_err gets worse, not better
- `kinematics_solver_ik_links: ["panda_link8", "panda_hand_tcp"]` → RViz segfault (exit -11)
- Approach stage BEFORE GenerateGraspPose/ComputeIK → CartesianPath uses random IK seeds, always fails
- Using `panda_hand_tcp` as the setIKFrame for the approach stage → frame mismatch with KDL tip
