# Task: Create Stack Cube Robot Skill

Create a new robot skill for stacking a held cube onto a detected base cube. This is nearly identical to `pick_cube_robot_skill_server` but detects a base cube, computes a stacking pose with Z-offset, and calls `MTCPlaceCube` instead of `MTCPickCube`.

## Overview

**Purpose:** Stack a cube (already in gripper) onto a detected base cube.

**Pipeline:**
1. Detect base cube using perception (same as pick cube)
2. Apply point cloud transforms (same as pick cube)
3. Run cube pipeline to get base cube pose (same as pick cube)
4. Transform to world frame and project to XY-plane (same as pick cube)
5. **NEW: Add Z-offset for stacking** - shift position up by `(base_cube_size + picked_cube_size) / 2`
6. Apply optional cube pose adjustments (same as pick cube)
7. **NEW: Call MTCPlaceCube action** instead of MTCPickCube
8. Return result

## Pre-conditions

- ✅ Robot is already holding a cube (from previous pick action)
- ✅ There is a base cube in view to detect and stack onto

## References

**PRIMARY REFERENCE (copy structure from here):**
- [/src/crl_paper_1/robot_skills/robot_skills_servers/robot_skills_servers/pick_cube_robot_skill_server.py](/src/crl_paper_1/robot_skills/robot_skills_servers/robot_skills_servers/pick_cube_robot_skill_server.py)

**ACTION DEFINITIONS:**
- [/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/PickCubeRobotSkill.action](/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/PickCubeRobotSkill.action) - For reference
- [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPlaceCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPlaceCube.action) - Action to call

**SUPPORTING FILES:**
- [/src/crl_paper_1/robot_skills/robot_skills_servers/config/pick_cube_robot_skill_params.yaml](/src/crl_paper_1/robot_skills/robot_skills_servers/config/pick_cube_robot_skill_params.yaml) - Config structure
- [/src/crl_paper_1/robot_skills/robot_skills_servers/launch/pick_cube_robot_skill.launch.py](/src/crl_paper_1/robot_skills/robot_skills_servers/launch/pick_cube_robot_skill.launch.py) - Launch structure
- [/src/crl_paper_1/robot_skills/robot_skills_servers/README.md](/src/crl_paper_1/robot_skills/robot_skills_servers/README.md) - Documentation structure

## Files to Create

### 1. Action Definition

Create `robot_skills_interfaces/action/StackCubeRobotSkill.action`:

```
# Goal: Stack held cube onto detected base cube
string prompt                        # Natural language description of base cube (e.g., "red cube")
float32 base_cube_size              # Expected base cube side length in meters
float32 picked_cube_size            # Size of cube currently held in gripper in meters

---

# Result: Outcome of stacking operation
bool success                         # True if cube was stacked successfully
string message                       # Description of success or failure reason

---

# Feedback: High-level status during pipeline execution
string status                        # Human-readable status
```

### 2. Server Implementation

Create `robot_skills_servers/robot_skills_servers/stack_cube_robot_skill_server.py`:

**Copy the entire structure from `pick_cube_robot_skill_server.py` and make these specific changes:**

**Node name:**
```python
super().__init__("stack_cube_robot_skill_server")
```

**Action type:**
```python
from robot_skills_interfaces.action import StackCubeRobotSkill
# ...
self._action_server = ActionServer(
    self, StackCubeRobotSkill, "stack_cube_robot_skill", ...)
```

**Action client - use MTCPlaceCube instead of PickCube:**
```python
from mtc_executor_interfaces.action import MTCPlaceCube

self.mtc_client = ActionClient(self, MTCPlaceCube, '/mtc_place_cube')
```

**After projection to world XY-plane, add Z-offset calculation:**
```python
# After: if self.get_parameter('project_to_world_xy').value: ...
# And after projection is complete

# Add Z-offset for stacking
z_offset = (goal.base_cube_size + goal.picked_cube_size) / 2.0
cube.pose[2, 3] += z_offset  # Shift Z position up
self.get_logger().debug(f'Added stacking Z-offset: {z_offset}m')

# Then continue with: Apply cube pose adjustments (rotation + translation)
```

**Convert cube to MTCPlaceCube goal (not PickCube):**
```python
def _cube_to_mtc_goal(self, cube, frame_id: str) -> MTCPlaceCube.Goal:
    """Convert Cube object to MTCPlaceCube action goal."""
    goal = MTCPlaceCube.Goal()
    
    # Set cube_place_pose (not target_pose)
    goal.cube_place_pose.header.frame_id = frame_id
    # ... convert cube.pose to PoseStamped
    
    # Use picked_cube_size for MTC action
    goal.side_length = self._current_goal.picked_cube_size
    
    return goal
```

**Update all logging to say "StackCubeRobotSkill" instead of "PickCubeRobotSkill"**

**All other code:** Copy exactly from pick_cube_robot_skill_server.py (same parameters, same perception pipeline, same structure)

### 3. Configuration File

Create `robot_skills_servers/config/stack_cube_robot_skill_params.yaml`:

Copy `pick_cube_robot_skill_params.yaml` exactly. Change only the node name:

```yaml
stack_cube_robot_skill_server:
  ros__parameters:
    # ... rest identical to pick_cube_robot_skill_params.yaml
```

### 4. Launch File

Create `robot_skills_servers/launch/stack_cube_robot_skill.launch.py`:

Copy `pick_cube_robot_skill.launch.py` exactly. Change:
- Executable: `stack_cube_robot_skill_server`
- Node name: `stack_cube_robot_skill_server`
- Config file: `stack_cube_robot_skill_params.yaml`

### 5. Documentation

Edit `robot_skills_servers/README.md`:

Add a new section titled **"stack_cube_robot_skill_server"** following the same structure as the pick_cube_robot_skill_server section. Update:
- Description: "Stacks a held cube onto a detected base cube"
- Launch command
- Example action call with base_cube_size and picked_cube_size fields

## Package Configuration Updates

### robot_skills_interfaces/CMakeLists.txt

Add `StackCubeRobotSkill.action` to the `rosidl_generate_interfaces` call.

### robot_skills_servers/setup.py

Add entry point:
```python
'stack_cube_robot_skill_server = robot_skills_servers.stack_cube_robot_skill_server:main',
```

### robot_skills_servers/package.xml

No changes needed (same dependencies as pick_cube_robot_skill_server).

## Key Implementation Points

1. **Copy pick_cube_robot_skill_server.py structure exactly** - same class structure, same parameters, same perception pipeline
2. **Z-offset calculation:** `z_offset = (base_cube_size + picked_cube_size) / 2.0`
3. **Z-offset timing:** Apply AFTER projection to XY-plane, BEFORE optional cube pose adjustments
4. **Use MTCPlaceCube action:** Not PickCube - different action client and goal type
5. **Goal field mapping:** 
   - `prompt` → used for perception (describe base cube)
   - `base_cube_size` → used for cube perception pipeline and Z-offset
   - `picked_cube_size` → used for Z-offset and MTCPlaceCube.side_length

## Testing

```bash
# Terminal 1: Launch full system
ros2 launch mtc_executor_servers moveit.launch.py
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py
ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py
ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py

# Terminal 2: Launch stack cube server
colcon build --packages-select robot_skills_interfaces robot_skills_servers
source install/setup.bash
ros2 launch robot_skills_servers stack_cube_robot_skill.launch.py

# Terminal 3: First pick a cube
ros2 action send_goal /pick_cube_robot_skill robot_skills_interfaces/action/PickCubeRobotSkill \
  "{prompt: 'red cube', cube_size: 0.04}"

# Terminal 4: Then stack it on another cube
ros2 action send_goal /stack_cube_robot_skill robot_skills_interfaces/action/StackCubeRobotSkill \
  "{prompt: 'blue cube', base_cube_size: 0.04, picked_cube_size: 0.04}"
```

## Important Notes

- This is a **copy of pick_cube_robot_skill_server** with minimal changes
- The agent should read pick_cube_robot_skill_server.py to understand the full structure
- Only differences: node name, action types, Z-offset calculation, MTCPlaceCube call
- All perception parameters, adjustment parameters, TF2 logic, error handling - **copy exactly**
- The Z-offset is applied to `cube.pose[2, 3]` (Z position in world frame)

## Non-Goals

- ❌ Do NOT modify pick_cube_robot_skill files
- ❌ Do NOT change the perception pipeline logic
- ❌ Do NOT add safety gap to Z-offset (cubes touch perfectly)
- ❌ Do NOT modify adjustment parameter structure
