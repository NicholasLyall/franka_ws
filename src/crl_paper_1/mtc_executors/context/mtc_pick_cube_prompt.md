# Add Pick Cube MTC Skill (ROS 2 Action) – Coding Agent Prompt

## Context

You previously created an example action-based MTC pipeline (“PickPlaceCylinder”) inside:

```
src/robot_skills_mtc_actions/
  ├── robot_skills_interfaces
  └── robot_skills_mtc_servers
```

Now you must add a **second example skill**: an MTC action server that **picks a cube and returns to the "ready" named state while holding the cube**.

This new implementation must **mirror the structure and style** of the existing working cylinder example as closely as possible, with **minimal edits** limited to what is required to add the new action, new server node, and documentation.

You are not implementing perception. The cube pose/size are passed into the action goal by some external node.

### References

- [src/robot_skills_mtc_actions/robot_skills_mtc_servers/pick_place_example.md](/src/robot_skills_mtc_actions/robot_skills_mtc_servers/pick_place_example.md)
- [src/robot_skills_mtc_actions/robot_skills_mtc_servers/src/pick_place_cylinder_server.cpp](/src/robot_skills_mtc_actions/robot_skills_mtc_servers/src/pick_place_cylinder_server.cpp)
- [src/robot_skills_mtc_actions/robot_skills_mtc_servers/launch/pick_place_cylinder_server.launch.py](/src/robot_skills_mtc_actions/robot_skills_mtc_servers/launch/pick_place_cylinder_server.launch.py)
- [src/robot_skills_mtc_actions/robot_skills_interfaces/action/PickPlaceCylinder.action](/src/robot_skills_mtc_actions/robot_skills_interfaces/action/PickPlaceCylinder.action)

---

## High-Level Behavior

**PickCube pipeline:**
1. Action goal receives cube pose and size (`PoseStamped target_pose`, `float64 side_length`).
2. Planning scene is initialized:
   - Static obstacles are added **once** (on startup) in an idempotent way (safe to re-run without duplicating).
3. For every goal:
   - Remove prior target cube (`"target_cube"`) if present.
   - Add a new cube collision object using the goal pose and side length.
   - Ensure gripper is open before grasp.
   - Approach above the cube (pregrasp) along the cube’s **local +Z axis** by an offset distance.
   - Descend along the cube’s **local -Z axis** until the gripper encloses the cube.
   - Close gripper to grasp.
   - Attach the cube collision object to the end effector / hand in the planning scene.
   - Lift back along cube local +Z axis to the pregrasp offset.
   - Return to the **named** MoveIt state `"ready"` (same pattern as cylinder example).
   - Leave the robot at `"ready"` while still grasping/attached to the cube.
   - Cleanup planning scene: remove target cube object if it is not attached; otherwise keep attachment consistent (see details below).

**Concurrency / cancel:**
- Reject a new goal if one is already active.
- Cancel is not implemented (reject cancel requests clearly).

---

# Required Changes (Minimal Scope)

## Package 1: `robot_skills_interfaces`

### Add Action Definition

Create a new file:

```
robot_skills_interfaces/action/PickCube.action
```

**Goal:**
```
geometry_msgs/PoseStamped target_pose
float64 side_length
```

Constraints:
- `target_pose.header.frame_id` MUST equal `"world"`.
- If not `"world"`, reject the goal and return a result with `success=false` and a helpful `error_message`.
- Caller is responsible for transforms into `"world"`.

**Result:**
```
bool success
string error_message
```

**Feedback (optional but encouraged):**
```
string current_stage
```

### Update build files

Update `CMakeLists.txt` / `package.xml` as needed to generate the new action message.
Make sure existing action(s) still build.

---

## Package 2: `robot_skills_mtc_servers`

### Add a new action server node (C++)

Create a new node that implements the action server for `PickCube`.

**Naming conventions:**
- Action message type: `robot_skills_interfaces::action::PickCube`
- Collision object id: `"target_cube"`
- Action topic name: `/mtc_pick_cube`
- Node name: `mtc_pick_cube_server`

### Use the cylinder server as the example

Locate the existing working server (the one created for `PickPlaceCylinder`) and follow the same patterns for:

- rclcpp_action server creation
- goal validation
- concurrency (reject if active)
- threading model (execute goal in worker thread)
- result reporting + logging
- planning scene manipulation helpers
- MTC task construction style

Keep code structure and style consistent.

---

# Detailed Implementation Requirements

## 1) Pose / axis conventions (important)

**We intentionally use the cube’s pose axes, not the world axes.**

- Pregrasp offset is along **cube local +Z**.
- Approach/descend is along **cube local -Z**.
- Lift is along **cube local +Z**.

This is designed assuming cube Z is approximately aligned with world Z (top-down pick), but using cube axes allows callers to modify orientation if they want alternate approaches (e.g., side pick) by providing a different `target_pose.orientation`.

**Document this clearly** in the example docs.

### Gripper alignment requirement

- “Gripper finger opening aligned with cube X (yaw aligned)”:
  - Interpret as: the end-effector orientation should be chosen such that the gripper’s **opening axis** is parallel to the cube’s local **X axis**.
  - In practice: you may use the cube’s orientation as the base and apply a **fixed rotation** to map cube axes to the robot end-effector grasp frame.
  - Use the existing cylinder pipeline’s orientation logic as a reference; keep it simple and deterministic.
  - If the cube pose orientation is already appropriate, the fixed offset should yield a sensible grasp.

If needed, expose a parameter for a fixed grasp-frame quaternion offset (default identity) to allow future adjustment without code changes.

---

## 2) Planning scene + attachment behavior

### Static obstacles
- Add static obstacles once on startup (idempotent).
- Use stable object IDs (same as cylinder example) so repeated launches/goals behave.

### Per-goal cube target
- Before adding the new target cube, remove any lingering `"target_cube"` collision object if it exists and is not attached.
- Add cube as a collision object at the provided pose.

### During grasp
- Ensure collisions are enabled/considered for the cube before grasp and until lift is complete (follow the cylinder example’s approach).
- Attach the cube to the end-effector after successful close/grasp stage (same planning-scene attach concept as the cylinder pipeline).
- After returning home, keep the cube attached (robot is holding it).

### Cleanup
- If you attach the cube, do **not** remove it from the world in a way that breaks the attachment. Keep planning scene consistent.
- If your pipeline removes the world object after attaching (common pattern), ensure attachment remains and the action can be called again later (i.e., detach/remove on next goal or on startup if needed).

---

## 3) Parameters (keep minimal but useful)

Add parameters in the new server node with defaults suitable for your environment:

- `pregrasp_offset` (meters): distance above cube along local +Z
- `approach_distance` (meters): how far to descend along local -Z (often equals `pregrasp_offset`, but can be separate)
- Optional:
  - `grasp_frame_quat_offset` (xyzw) if you choose to implement a fixed orientation offset
- Keep parameter style similar to cylinder node.

Do not add lots of new parameters; this is a reference implementation.

---

## 4) MTC pipeline structure (suggested stages)

Follow the existing cylinder task construction patterns and planners (sampling, cartesian, interpolation planners) where applicable.

Suggested stage outline:

1. **Open Gripper** (if your existing code has an “open” stage)
2. **MoveTo pregrasp** pose (pose above cube)
3. **Cartesian approach** (descend along local -Z)
4. **Close Gripper**
5. **Attach object** (planning scene)
6. **Cartesian lift** (ascend along local +Z)
7. **Return home** to `"ready"` named target
   - Use the exact pattern from the cylinder example:
     ```cpp
     auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
     stage->properties().set("group", arm_group_name);
     stage->setGoal("ready");
     task.add(std::move(stage));
     ```

Make sure the final state is: **robot at ready, cube held**.

---

## 5) Action server behavior

- Reject non-`"world"` frame goals.
- Reject new goal if one active.
- Cancel not implemented:
  - In cancel callback: reject with a log message stating cancel is not supported.
- Execute goal in separate thread:
  - Do not block the executor.
- Provide clear result messages:
  - `success=true` only if task planned and executed successfully.
  - If planning fails, include an actionable message.

---

# Launch + Docs

## Launch file

Add a launch file for the new server, similar to the cylinder example:

- Launch MoveIt (copy/reuse the same `moveit.launch.py` that already exists in `robot_skills_mtc_servers` from the previous task).
- Launch `mtc_pick_cube_server` node.
- Keep naming, parameter passing, and remaps consistent with existing example.

## Documentation

Add a new file:

```
src/robot_skills_mtc_actions/pick_cube_example.md
```

It must include:

1. Build instructions (colcon)
2. Launch instructions
3. CLI action send goal example (complete YAML), using `/mtc_pick_cube`

Include a note emphasizing:
- Pose must be in `"world"` frame (or it is rejected)
- Approach is performed along cube local Z axis derived from orientation
- Caller can modify orientation to achieve different approach directions

Example CLI structure (fill in correct package/type names):

```
ros2 action send_goal /mtc_pick_cube robot_skills_interfaces/action/PickCube "
{
  target_pose: {
    header: { frame_id: world },
    pose: {
      position: { x: 0.5, y: 0.0, z: 0.2 },
      orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }
    }
  },
  side_length: 0.04
}"
```

---

# Output Requirements

When you are done, provide:

- A concise summary of what files were added/edited
- The final directory structure for `src/robot_skills_mtc_actions/`
- Exact CLI commands to build + launch + test

Keep changes minimal and strictly within the two packages + docs.

---

End of prompt.
