# MTC Action Wrapper -- Coding Agent Prompt

## Overview

You are tasked with adapting an existing MoveIt Task Constructor (MTC)
pick-and-place demo into a reusable, production-style ROS 2 action-based
architecture.

The goal is to wrap the existing working demo pipeline in a ROS 2 action
interface so that:

-   The MTC pipeline is responsible **only** for motion planning and
    execution.
-   No perception logic is included.
-   All object pose and size information is passed through an action
    goal.
-   The implementation is reusable and production-quality.
-   The resulting architecture serves as a reference example for future
    MTC skill implementations.

This implementation will live inside:

    src/robot_skills_mtc_actions/

Inside this directory you must create two new ROS 2 packages.

------------------------------------------------------------------------

# Required Packages

## 1. robot_skills_interfaces

This package:

-   Contains ONLY action definitions
-   Contains NO executable nodes
-   Exists solely to generate and share custom action message types

### Action Definition

Create:

    action/PickPlaceCylinder.action

### Goal

    geometry_msgs/PoseStamped target_pose
    float64 radius
    float64 height

Requirements:

-   `target_pose.header.frame_id` MUST be `"world"`.
-   If frame_id is anything else → reject the goal and return an error.
-   The caller is responsible for frame transformations.

### Result

    bool success
    string error_message

### Feedback (Optional)

You may include:

    string current_stage

------------------------------------------------------------------------

## 2. robot_skills_mtc_servers

This package contains:

-   The MTC action server implementation (C++)
-   Launch files
-   MoveIt launch copy
-   Example usage documentation

It must:

-   Depend on MoveIt and MTC
-   Depend on `robot_skills_interfaces`
-   NOT depend on perception packages
-   Be self-contained

------------------------------------------------------------------------

# Implementation Requirements

## Language

C++ only using:

-   rclcpp
-   rclcpp_action

No Python.

------------------------------------------------------------------------

# Action Server Behavior

## Action Name

    PickPlaceCylinder

## Collision Object ID

Use exactly:

    "target_cylinder"

------------------------------------------------------------------------

# Execution Model (Production-Style)

-   If a goal is active → reject new goals.
-   Cancel requests → not implemented (reject cancel).
-   Execution must run in a separate thread (do NOT block executor).
-   Return success/failure in Result.

------------------------------------------------------------------------

# Planning Scene Behavior

On each goal:

1.  Remove any existing `"target_cylinder"` object.
2.  Add new cylinder using goal pose + radius + height.
3.  Execute MTC pipeline.
4.  Remove cylinder after completion (success or failure).

The action must be callable repeatedly.

------------------------------------------------------------------------

# Place Pose Parameterization

The place pose must:

-   Match the default behavior of the existing demo.
-   Be configurable via ROS 2 node parameters.

Expose parameters:

    place_pose.position.x
    place_pose.position.y
    place_pose.position.z
    place_pose.orientation.x
    place_pose.orientation.y
    place_pose.orientation.z
    place_pose.orientation.w

Use the existing demo's default values.

------------------------------------------------------------------------

# Reference Existing Demo Code

Mirror behavior from:

- [src/franka_pick_place_demo/src/mtc_node.cpp](/src/franka_pick_place_demo/src/mtc_node.cpp)
- [src/franka_pick_place_demo_object_detection/src/mtc_node.cpp](/src/franka_pick_place_demo_object_detection/src/mtc_node.cpp)
- [src/franka_pick_place_demo_object_detection/launch/pick_place_node.launch.py](/src/franka_pick_place_demo_object_detection/launch/pick_place_node.launch.py)
- [src/franka_pick_place_demo/launch/moveit.launch.py](/src/franka_pick_place_demo/launch/moveit.launch.py)
- [src/franka_pick_place_demo_object_detection/README.md](/src/franka_pick_place_demo_object_detection/README.md)

The new implementation should remain as structurally similar as possible
to the demo, but:

-   Remove perception dependency
-   Replace service call with action goal input

------------------------------------------------------------------------

# Launch Requirements

Provide:

-   Action server launch file
-   Copy of moveit.launch.py inside this package
-   Example launch instructions

------------------------------------------------------------------------

# Deliverables

The coding agent must output:

-   Full directory structure
-   package.xml for both packages
-   CMakeLists.txt for both packages
-   PickPlaceCylinder.action file
-   Action server C++ implementation
-   Launch files
-   pick_place_example.md usage guide

------------------------------------------------------------------------

# CLI Test Example

Provide example:

    ros2 action send_goal /pick_place_cylinder robot_skills_interfaces/action/PickPlaceCylinder ...

Include full YAML-formatted goal example.

------------------------------------------------------------------------

# Architectural Intent

This example is a stepping stone toward a larger skill-based
architecture where:

-   Each MTC pipeline is its own ROS 2 action.
-   Perception is handled externally.
-   Static obstacles may be added by other nodes.
-   Each skill only adds/removes its own target object.

Keep the implementation clean, modular, and production-ready.

------------------------------------------------------------------------

End of Prompt
