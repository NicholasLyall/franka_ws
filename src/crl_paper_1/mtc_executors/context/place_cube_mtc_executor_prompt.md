# Task: Create Place Cube MTC Executor

Create a new MTC executor for placing a cube at a target pose. This will later be used by robot skills like "place cube in drawer."

## Language

**C++ implementation** - follow the same patterns as `mtc_pick_cube_server.cpp`

## Files to Create

1. **Action definition:** `mtc_executor_interfaces/action/MTCPlaceCube.action`
2. **Server implementation:** `mtc_executor_servers/src/mtc_place_cube_server.cpp`
3. **Launch file:** `mtc_executor_servers/launch/mtc_place_cube_server.launch.py`
4. **Documentation:** `mtc_executors/place_cube_example.md`

## References

**PRIMARY REFERENCES (study these closely):**
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp` - Server structure and patterns to follow
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/pick_place_cylinder_server.cpp` - Place logic reference
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/include/mtc_executor_servers/static_scene_setup.hpp` - Static obstacles

**SUPPORTING REFERENCES:**
- `/src/crl_paper_1/mtc_executors/pick_cube_example.md` - Documentation style
- `/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action` - Action structure
- `/src/crl_paper_1/mtc_executors/mtc_executor_servers/launch/mtc_pick_cube_server.launch.py` - Launch file pattern

## Action Definition

Create `mtc_executor_interfaces/action/MTCPlaceCube.action`:

```
# Goal: Place a cube at target location
geometry_msgs/PoseStamped cube_place_pose  # Where to place cube (world frame)
float32 side_length                        # Cube side length in meters

---

# Result
bool success
string error_message

---

# Feedback
string status
```

**Note:** The action is called `MTCPlaceCube` (with MTC prefix) to distinguish it from robot skill actions like `PlaceCubeRobotSkill`.

## Pre-conditions

When this action is called:
- ✅ Cube is already gripped by the robot
- ✅ Robot can be at any position (will use current state as starting point)
- ✅ Cube is NOT in planning scene yet (server will add it as attached)

## Implementation Requirements

### Parameters

Use the **same three parameters** as `mtc_pick_cube_server.cpp`:

```cpp
// MoveIt / MTC group parameters
node_->get_parameter_or("arm_group", arm_group_name_, std::string("fr3_arm"));
node_->get_parameter_or("eef_group", eef_group_name_, std::string("fr3_hand"));
node_->get_parameter_or("ik_frame", ik_frame_, std::string("fr3_hand_tcp"));

RCLCPP_INFO(node_->get_logger(),
  "Parameters:\n  arm_group:  %s\n  eef_group:  %s\n  ik_frame:   %s",
  arm_group_name_.c_str(), eef_group_name_.c_str(), ik_frame_.c_str());
```

**Do NOT add additional parameters** for approach distance, lift distance, velocity scaling, etc. Use reasonable hardcoded values in the implementation.

### Static Obstacles

Call `setupStaticObstacles()` from the shared header:

```cpp
#include "mtc_executor_servers/static_scene_setup.hpp"

// In constructor:
planning_scene_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();
mtc_executor_servers::setupStaticObstacles(*planning_scene_);
```

### Goal Concurrency

**Refuse concurrent goals** - same pattern as pick cube:
- Use `goal_active_` flag
- Reject new goals if one is already executing
- Log rejection with clear message

### Pipeline Stages

**Stage 1: Add Cube as Attached Collision Object**

The cube is already gripped. Add it to planning scene as attached to the gripper:

```cpp
// Cube transform relative to fr3_hand_tcp:
// - No translation (centered in gripper)
// - 180° pitch rotation (Z-axis flip)
// This matches the expected grasp from pick cube

moveit_msgs::msg::AttachedCollisionObject attached_object;
attached_object.link_name = "fr3_hand";
attached_object.object.header.frame_id = "fr3_hand_tcp";
attached_object.object.id = "target_cube";

// Cube geometry
shape_msgs::msg::SolidPrimitive cube;
cube.type = cube.BOX;
cube.dimensions = {side_length, side_length, side_length};

// Transform: 180° pitch (rotate around Y-axis)
geometry_msgs::msg::Pose cube_pose;
cube_pose.position.x = 0.0;
cube_pose.position.y = 0.0;
cube_pose.position.z = 0.0;
cube_pose.orientation.x = 0.0;
cube_pose.orientation.y = 1.0;  // 180° pitch
cube_pose.orientation.z = 0.0;
cube_pose.orientation.w = 0.0;

attached_object.object.primitives = {cube};
attached_object.object.primitive_poses = {cube_pose};
attached_object.object.operation = moveit_msgs::msg::CollisionObject::ADD;

planning_scene_->applyAttachedCollisionObject(attached_object);
```

**Stage 2: Current State**

Use `mtc::stages::CurrentState` to start from robot's current position.

**Stage 3: Move to Approach Position**

Move to a position above the target (e.g., 0.15m above target pose along world Z-axis).

Use `mtc::stages::MoveTo` or `mtc::stages::MoveRelative` as appropriate.

**Stage 4: Approach (Cartesian Move Downward)**

Move straight down from approach to target pose using `mtc::stages::MoveRelative`:
- Move relative to `fr3_hand_tcp` frame
- Direction: +Z in hand frame (toward fingers)
- Distance: ~0.15m (matching approach offset)

**Stage 5: Open Gripper**

Open gripper to release cube using gripper action client.

**Stage 6: Detach Cube**

```cpp
moveit_msgs::msg::AttachedCollisionObject detach_object;
detach_object.object.id = "target_cube";
detach_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
planning_scene_->applyAttachedCollisionObject(detach_object);

// Add cube back to planning scene at place location
// (prevents robot from immediately colliding with placed cube)
moveit_msgs::msg::CollisionObject cube_at_place;
cube_at_place.header.frame_id = "world";
cube_at_place.id = "placed_cube";
cube_at_place.primitives = {cube};
cube_at_place.primitive_poses = {goal_pose.pose};  // From action goal
cube_at_place.operation = moveit_msgs::msg::CollisionObject::ADD;
planning_scene_->applyCollisionObject(cube_at_place);
```

**Stage 7: Lift (Cartesian Move Upward)**

Move straight up from place pose using `mtc::stages::MoveRelative`:
- Move relative to `fr3_hand_tcp` frame
- Direction: -Z in hand frame (away from fingers)
- Distance: ~0.15m

**Stage 8: Move to Ready**

Move to the "ready" named joint state.

**Stage 9: Remove Cube from Scene**

```cpp
planning_scene_->removeCollisionObjects({"target_cube", "placed_cube"});
```

### Recovery Behavior

On failure at any stage:
- **If gripper NOT yet opened:** Cube still gripped, return to ready (keep gripping)
- **If gripper opened:** Cube dropped, return to ready (leave gripper open)
- **Implementation:** Don't add gripper recovery action - just move back to ready
- Return action result with `success=false` and descriptive `error_message`

This handles all cases:
- Planning failures → cube stays gripped, return to ready
- Execution failures before open → cube stays gripped, return to ready
- Execution failures after open → cube dropped, return to ready

### Logging

Follow pick cube patterns:
- Log goal acceptance with pose and size
- Log each major stage completion
- Log errors with descriptive messages
- Log final success/failure

## Launch File

Create `mtc_executor_servers/launch/mtc_place_cube_server.launch.py`:

- Follow the exact pattern from `mtc_pick_cube_server.launch.py`
- Change node executable to `mtc_place_cube_server`
- Change node name to `mtc_place_cube_server`
- Use same parameter passing structure

## Documentation

Create `mtc_executors/place_cube_example.md`:

- Follow structure of `pick_cube_example.md`
- Explain pre-conditions (cube already gripped)
- Show launch commands
- Show example action goal
- Explain pipeline stages
- Note that this is for placing a cube, not a full pick-and-place

## CMakeLists.txt Updates

Add to `mtc_executor_servers/CMakeLists.txt`:

```cmake
# Add executable
add_executable(mtc_place_cube_server src/mtc_place_cube_server.cpp)
ament_target_dependencies(mtc_place_cube_server ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_link_libraries(mtc_place_cube_server ${moveit_task_constructor_core_LIBRARIES})

# Install
install(TARGETS mtc_place_cube_server
  DESTINATION lib/${PROJECT_NAME})
```

And add the launch file to install section.

## CMakeLists.txt for Action

Add `MTCPlaceCube.action` to the `rosidl_generate_interfaces` call in `mtc_executor_interfaces/CMakeLists.txt`.

## Testing

```bash
# Terminal 1: MoveIt
ros2 launch mtc_executor_servers moveit.launch.py

# Terminal 2: Place cube server
colcon build --packages-select mtc_executor_interfaces mtc_executor_servers
source install/setup.bash
ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py

# Terminal 3: First pick a cube
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube \
  "{target_pose: {header: {frame_id: 'world'}, pose: {position: {x: 0.6, y: 0.2, z: 0.03}, \
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, side_length: 0.04}"

# Terminal 4: Then place it
ros2 action send_goal /mtc_place_cube mtc_executor_interfaces/action/MTCPlaceCube \
  "{cube_place_pose: {header: {frame_id: 'world'}, pose: {position: {x: 0.5, y: -0.2, z: 0.03}, \
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, side_length: 0.04}"
```

## Important Notes

- **Do NOT modify existing actions** (PickCube.action remains unchanged)
- Use `mtc::stages::MoveRelative` for approach and lift (Cartesian moves)
- Use `mtc::stages::MoveTo` for "ready" position
- Hardcode reasonable values for distances (~0.15m for approach/lift)
- The cube attachment transform (180° pitch, no translation) is **critical** - it must match the grasp from pick cube
- Refuse concurrent goals with clear logging
- Follow pick cube's code structure and style exactly

## Non-Goals

- ❌ Do NOT add configurable approach/lift distances as parameters
- ❌ Do NOT add velocity/acceleration scaling parameters
- ❌ Do NOT create a combined pick-and-place action
- ❌ Do NOT modify pick cube server or action
