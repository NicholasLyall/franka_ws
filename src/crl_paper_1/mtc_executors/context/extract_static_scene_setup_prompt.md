# Task: Extract Static Planning Scene Setup to Shared Header

## Objective

Extract the `setupStaticObstacles()` function from `mtc_pick_cube_server.cpp` into a shared header file so all MTC executor servers can use the same static obstacle configuration without code duplication.

## Context

Currently each MTC executor server has its own copy of `setupStaticObstacles()` which adds static environment obstacles like tables and walls to the MoveIt planning scene. To edit the static obstacles, you must modify each server individually. This creates maintenance burden and risk of inconsistency. Note that currently there is only one `mtc_pick_cube_server` server and one example `pick_place_cylinder_server` sever but more MTC executor servers will be added later.

**Goal:** One shared function for static obstacles that all servers can call at startup.

## File Structure

```
mtc_executor_servers/
├── include/
│   └── mtc_executor_servers/
│       └── static_scene_setup.hpp    # NEW - create this
├── src/
│   └── mtc_pick_cube_server.cpp      # EDIT - use shared header
├── CMakeLists.txt                     # EDIT - add include directory
└── package.xml                        # No changes needed
```

## Task Details

### 1. Create New Header File

Create `include/mtc_executor_servers/static_scene_setup.hpp`:

```cpp
#ifndef MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_
#define MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace mtc_executor_servers
{

/**
 * @brief Add static environment obstacles to planning scene.
 * 
 * Adds tables, walls, and other fixed obstacles that don't move during operation.
 * Call this once at server startup. Idempotent - safe to call multiple times.
 * 
 * To modify static obstacles: edit this function. Changes automatically apply to all executors.
 * 
 * @param planning_scene PlanningSceneInterface instance from the executor server
 * @param reference_frame Frame in which obstacles are defined (default: "panda_link0")
 */
inline void setupStaticObstacles(
    moveit::planning_interface::PlanningSceneInterface& planning_scene,
    const std::string& reference_frame = "panda_link0")
{
    // Helper lambda to add a box obstacle
    auto addBox = [&](const std::string& id,
                      double size_x, double size_y, double size_z,
                      double pos_x, double pos_y, double pos_z)
    {
        moveit_msgs::msg::CollisionObject collision_object;
        collision_object.header.frame_id = reference_frame;
        collision_object.id = id;
        collision_object.operation = moveit_msgs::msg::CollisionObject::ADD;

        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions = {size_x, size_y, size_z};

        geometry_msgs::msg::Pose pose;
        pose.position.x = pos_x;
        pose.position.y = pos_y;
        pose.position.z = pos_z;
        pose.orientation.w = 1.0;

        collision_object.primitives = {primitive};
        collision_object.primitive_poses = {pose};

        planning_scene.applyCollisionObject(collision_object);
    };

    // Static obstacles - EDIT HERE to change environment
    // Copy the exact obstacle definitions from setupStaticObstacles() in mtc_pick_cube_server.cpp
    addBox("box_left",  1.0, 1.0, 0.2, -0.3, -0.6, -0.1);
    addBox("box_right", 1.0, 1.0, 0.2, -0.3,  0.6, -0.1);
    addBox("table1",    0.2, 0.5, 0.2,  0.5, -0.25, 0.0);
    addBox("table2",    0.2, 0.5, 0.2,  0.5,  0.25, 0.0);
}

}  // namespace mtc_executor_servers

#endif  // MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_
```

**Important:** The lambda helper `addBox` is defined INSIDE the function. This is intentional - each server has its own class methods for adding temporary objects, so we don't want to conflict with those.

### 2. Update mtc_pick_cube_server.cpp

**Add include at top:**
```cpp
#include "mtc_executor_servers/static_scene_setup.hpp"
```

**In constructor, replace the call:**

Find this line:
```cpp
setupStaticObstacles();
```

Replace with:
```cpp
mtc_executor_servers::setupStaticObstacles(*planning_scene_);
```

**Remove the old method:**

Delete the entire `setupStaticObstacles()` method from the `PickCubeServer` class. Keep all the other helper methods (`addBox()`, `addCylinder()`, etc.) - those are still used for temporary objects during task execution.

### 3. Update CMakeLists.txt

Add the include directory so the header can be found:

Find the section that looks like:
```cmake
# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# ... other find_package calls ...
```

After the `find_package` calls, add:
```cmake
# Include directories
include_directories(include)
```

Also add install directive for headers (if not already present):
```cmake
# Install header files
install(DIRECTORY include/
  DESTINATION include
)
```

### 4. Testing

Build and test:

```bash
# Build
colcon build --packages-select mtc_executor_interfaces mtc_executor_servers \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# Test - follow pick_cube_example.md launch instructions
# Verify that static obstacles appear correctly in RViz planning scene
```

## What NOT to Change

- **Do NOT remove** `addBox()`, `addCylinder()`, or other helper methods from `PickCubeServer` class
  - These are still used for temporary collision objects during execution
  - Only the static obstacle setup is being shared
- **Do NOT modify** other MTC executor servers yet
  - This task only updates `mtc_pick_cube_server.cpp`
  - Other servers will be updated later to use the shared header
- **Do NOT change** the obstacle definitions unless asked
  - Copy them exactly from the existing `setupStaticObstacles()` method

## Why Header-Only (Inline Function)?

Using an inline function in a header (no .cpp file) is simpler because:
- No separate compilation needed
- Single file to maintain
- Standard C++ pattern for shared utilities
- Header automatically available to all files that include it

## Deliverable

After completion:
- New header file with shared `setupStaticObstacles()` function
- Updated `mtc_pick_cube_server.cpp` using the shared function
- Updated `CMakeLists.txt` with include directory
- Successful build and test

## References

- [/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp](/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp)