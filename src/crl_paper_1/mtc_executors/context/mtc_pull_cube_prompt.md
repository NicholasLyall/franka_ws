# Task: Create MTC Pull Cube Executor

Create a new MTC executor for pulling/opening a drawer by grasping a handle. This combines patterns from both `mtc_pick_cube_server.cpp` (grasp approach) and `mtc_place_cube_server.cpp` (retreat/cleanup).

## Overview

**Purpose:** Grasp a drawer handle and pull it open by a specified distance.

**Use case:** Open drawer robot skill will use perception to detect handle, then call this MTC executor.

## Action Definition

Create `mtc_executor_interfaces/action/MTCPullCube.action`:

```
# Goal: Pull a cube/handle along gripper axis
geometry_msgs/PoseStamped cube_pose    # Handle grasp pose (Z away from drawer, Y through opening)
float32 cube_size                      # Handle width (distance between gripper contact points)
float32 min_pull_distance              # Minimum pull distance in meters
float32 max_pull_distance              # Maximum pull distance in meters

---

# Result
bool success
string error_message

---

# Feedback
string status
```

**Frame conventions:**
- Cube Z-axis: Points away from drawer (perpendicular to drawer face)
- Cube Y-axis: Through handle opening (fingers will align with this)
- Cube X-axis: Along handle length

## Pipeline Structure

The execution pipeline combines pick_cube (initial grasp) and place_cube (retreat/cleanup) patterns:

### Phase 1: Setup and Grasp (Copy from pick_cube)

1. **Setup static obstacles** - Call `mtc_executor_servers::setupStaticObstacles()` once at initialization
2. **Remove previous cube** - Detach and remove any `target_cube` from previous goal
3. **Add target cube** - Add handle as collision object at `cube_pose`
4. **Open gripper** - Drop any physically held object, wait for joint states to settle
5. **Prepare task (MTC)** - Approach and position for grasp
6. **Close gripper** - Execute grasp

### Phase 2: Pull (NEW)

7. **Pull task (MTC)** - MoveRelative along hand frame -Z axis
   - Use `setMinMaxDistance(min_pull_distance, max_pull_distance)`
   - Direction: hand frame -Z (pulls gripper back, opening drawer)

### Phase 3: Release and Retreat (Copy from place_cube)

8. **Open gripper** - Release handle, wait for joint states to settle
9. **Detach and cleanup scene** - Detach `target_cube`, add `pulled_cube` at current location
10. **Retreat task (MTC)** - MoveRelative along hand frame -Z + MoveTo "ready"
11. **Final cleanup** - Remove `target_cube` and `pulled_cube` from scene

## Implementation References

**PRIMARY REFERENCES (copy these patterns):**
- [/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp](/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp) - Phases 1 & 2
- [/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_place_cube_server.cpp](/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_place_cube_server.cpp) - Phase 3

**SUPPORTING REFERENCES:**
- `/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action`
- `/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPlaceCube.action`
- `/src/crl_paper_1/mtc_executors/pick_cube_example.md`
- `/src/crl_paper_1/mtc_executors/place_cube_example.md`
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/launch/mtc_pick_cube_server.launch.py`
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/launch/mtc_place_cube_server.launch.py`
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/include/mtc_executor_servers/static_scene_setup.hpp`

## Key Implementation Details

### Class Structure
Follow `MtcPickCubeServer` structure exactly - same member variables, same callback patterns, same execution model (detached thread).

### Parameters
Use the same three parameters as pick_cube and place_cube:
```cpp
arm_group_name_  (default: "fr3_arm")
eef_group_name_  (default: "fr3_hand")
ik_frame_        (default: "fr3_hand_tcp")
```

### MTC Task: createPrepareTask()
Copy from pick_cube - approach and grasp positioning.

### MTC Task: createPullTask() (NEW)
```cpp
mtc::Task createPullTask()
{
  // Similar structure to createLiftReturnTask() in pick_cube
  // But only contains:
  // - CurrentState
  // - MoveRelative (hand frame -Z axis, use min/max pull distances from goal)
}
```

### MTC Task: createRetreatTask()
Copy from place_cube - retreat from handle and return to ready.

### Planning Scene Management
Follow pick_cube for adding `target_cube`, follow place_cube for detach/cleanup:
- Detach `target_cube` (removes attached object)
- Add `pulled_cube` at current location (prevents retreat collision)
- Final cleanup: remove both `target_cube` and `pulled_cube`

### Approach/Retreat Distances
Use `setMinMaxDistance(0.05, 0.15)` for both approach and retreat (consistent with current executors).

### Recovery Behavior
On any failure:
- Attempt to open gripper (if not already open)
- Execute recovery task: return to "ready" position
- Remove all dynamic collision objects (`target_cube`, `pulled_cube`)
- Return `success=false` with descriptive `error_message`

## Files to Create/Edit

**New files:**
1. `mtc_executor_interfaces/action/MTCPullCube.action`
2. `mtc_executor_servers/src/mtc_pull_cube_server.cpp`
3. `mtc_executor_servers/launch/mtc_pull_cube_server.launch.py`
4. `mtc_executors/pull_cube_example.md`

**Edit files:**
1. `mtc_executor_interfaces/CMakeLists.txt` - Add MTCPullCube.action
2. `mtc_executor_servers/CMakeLists.txt` - Add mtc_pull_cube_server executable

## Launch File

Copy `mtc_pick_cube_server.launch.py` structure. Change:
- Executable: `mtc_pull_cube_server`
- Node name: `mtc_pull_cube_server`

## Documentation

Create `pull_cube_example.md` following `pick_cube_example.md` structure:
- Pre-conditions: Gripper may be open/closed, robot at any position
- Pipeline stages
- Example launch and action call
- Frame conventions

## Testing

```bash
# Terminal 1: MoveIt
ros2 launch mtc_executor_servers moveit.launch.py

# Terminal 2: Pull cube server
colcon build --packages-select mtc_executor_interfaces mtc_executor_servers
source install/setup.bash
ros2 launch mtc_executor_servers mtc_pull_cube_server.launch.py

# Terminal 3: Test action
ros2 action send_goal /mtc_pull_cube mtc_executor_interfaces/action/MTCPullCube \
  "{cube_pose: {header: {frame_id: 'world'}, \
    pose: {position: {x: 0.5, y: 0.3, z: 0.15}, \
           orientation: {x: 0.0, y: 0.707, z: 0.0, w: 0.707}}}, \
   cube_size: 0.02, min_pull_distance: 0.15, max_pull_distance: 0.20}"
```

## Important Notes

- **Follow pick_cube pattern** for initial setup, grasp approach, and gripper control
- **Follow place_cube pattern** for detach/cleanup and retreat
- **NEW component:** Pull task using MoveRelative with goal's min/max distances
- The agent should examine reference files to understand patterns - don't over-specify implementation
- Goal concurrency, feedback, error handling - copy exactly from pick_cube
- Planning scene management - use both `target_cube` and `pulled_cube` like place_cube uses `target_cube` and `placed_cube`

## Non-Goals

- ❌ Do NOT modify existing pick_cube or place_cube servers
- ❌ Do NOT add new parameters beyond the standard three (arm_group, eef_group, ik_frame)
- ❌ Do NOT use single `pull_distance` - must be min/max pair
- ❌ Do NOT hardcode approach/retreat as parameters - use `setMinMaxDistance(0.05, 0.15)` directly
