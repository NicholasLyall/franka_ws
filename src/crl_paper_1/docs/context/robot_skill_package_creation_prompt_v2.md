# Task: Create robot skills directory and ROS2 packages

Your task is to create the `robot_skills` directory and then add two packages called `robot_skills_interfaces` and `robot_skills_servers`. The robot skills directory will make up the Robot manager. You will add the `pick_cube_robot_skill_server` but not the full `robot_skills_server`. These packages should be in python. Note that the robot skill actions will always call a related mtc executor action.

## References
- [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py) - Example perception pipeline to mimic for `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp](/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp) - The mtc server that will respond to the pick cube action call made by `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/mtc_executors/pick_cube_example.md](/src/crl_paper_1/mtc_executors/pick_cube_example.md)
- [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) - The mtc action to call within `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/perception/pipeline_action_implementations/README.md](/src/crl_paper_1/perception/pipeline_action_implementations/README.md)
- [/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action) - The action to base `PickCubeRobotSkill.action` off of.
- [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml) - The default parameters to mimic.

## Context

The robot skills directory will have all the packages related to the robot manager. You will not be fully implementing the robot manager. The end goal is to have a `robot_skills_server` that will be the server for all the robot skill pipelines. Currently, only the pick cube pipeline is ready. So you will be making a `pick_cube_robot_skill_server` that only servers the `PickCubeRobotSkill` action. Each robot skill pipeline will consist of a perception pipeline followed by a call to a specific mtc executor action. The directory and packages should be designed keeping in mind that there will be more robot skills added.

## Description

Within the `src/crl_paper_1/robot_skills` directory the structure of the `robot_skills_interfaces` and `robot_skills_servers` packages should be similar to `src/crl_paper_1/perception/pipeline_action_msgs` and `src/crl_paper_1/perception/pipeline_action_implementations` respectivly. The `PickCubeRobotSkill.action` should be based off of [/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action). The `pick_cube_robot_skill_server.py` should be based off of [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py) but it should end by calling the [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) action instead of publishing the cube object. The defalt parameters should be similar to [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml).

Note that `pipeline_action_msgs` and `pipeline_action_implementations` are perception demos and should not be used or depended on by anything in `robot_skills`. They are just meant as examples and their pipelines should be copied. The MTC executer actions will control the actual robot and be called by the robot skills. The robot skills are essentially wrapers around the full perception, planning, and control pipeline.

## Package Structure

```
robot_skills/
├── robot_skills_interfaces/
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── action/
│       └── PickCubeRobotSkill.action
└── robot_skills_servers/
    ├── setup.py
    ├── package.xml
    ├── robot_skills_servers/
    │   ├── __init__.py
    │   └── pick_cube_robot_skill_server.py
    ├── launch/
    │   └── pick_cube_robot_skill.launch.py
    ├── config/
    │   └── pick_cube_robot_skill_params.yaml
    └── README.md
```

## Dependencies

**robot_skills_interfaces:**
- Standard ROS2 interface package dependencies (ament_cmake, rosidl_default_generators)
- geometry_msgs (for PoseStamped if needed in future actions)

**robot_skills_servers:**
- robot_skills_interfaces (the action definitions)
- mtc_executor_interfaces (to call PickCube action)
- perception_pipelines (for CubePipeline)
- obj_seg_client (for segmentation)
- tf2_ros, tf2_geometry_msgs (for transforms)
- scipy (for rotations)
- rclpy, rclpy_action, sensor_msgs, geometry_msgs, message_filters

## TODO:
1) create a directory called `src/crl_paper_1/robot_skills`.
2) create a ros2 package called `robot_skills_interfaces`. 
3) create a ros2 action called `PickCubeRobotSkill.action` with the following format:

```
# Goal: Run full pick cube robot skill (perception + MTC execution)
string prompt                        # Natural language cube description e.g. "small red cube"
float32 cube_size                    # Expected cube side length in meters (e.g., 0.04)

---

# Result: Outcome of the full pipeline
bool success                         # True if cube was picked successfully
string message                       # Description of success or failure reason

---

# Feedback: High-level status during pipeline execution
string status                        # Human-readable status e.g. "Running segmentation..."
```
4) create a ros2 package called `robot_skills_servers`.
5) create a ros2 action server called `pick_cube_robot_skill_server` based on [find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py), which calls the [PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) action.
6) add a config file called `pick_cube_robot_skill_params.yaml` similar to [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml). Keep the adjustment parameters.
7) add a launch file called `pick_cube_robot_skill.launch.py` that launches the `pick_cube_robot_skill_server` node with parameters from the config file.
8) add documentation for `pick_cube_robot_skill_server` similar to [/src/crl_paper_1/perception/pipeline_action_implementations/README.md](/src/crl_paper_1/perception/pipeline_action_implementations/README.md)

## Pick Cube Robot Skill Pipeline

**Pipeline stages:**
* Receive action call with text prompt and cube size
* Get point cloud using obj_seg_client class
* Apply point cloud transform if enabled
* Use augmented point cloud as input to cube perception pipeline
* Receive cube pose (in camera frame)
* Transform cube to world frame (using TF2)
* Optional projection to XY-plane: remove roll/pitch, keep yaw
* Apply cube transform if enabled (rotation + translation)
* Convert cube to MTC PickCube action goal (world frame pose + side_length)
* Call MTC pick cube action and wait for completion
* Return result of full pick cube robot skill action

**Feedback stages (high-level only):**
- "Waiting for synchronized camera images..."
- "Running segmentation..."
- "Running cube pipeline..."
- "Calling MTC pick cube action..."
- "MTC execution in progress..." (while waiting for MTC)

**Goal concurrency:**
- Use the same pattern as find_cube_server_adjustable
- Only one goal active at a time
- Reject new goals while one is executing
- Use `_goal_active` flag with proper locking

**MTC action call:**
- The cube is already in world frame at this stage
- Convert Cube object to PickCube goal:
  - target_pose: cube.pose as PoseStamped in world frame
  - side_length: cube.cube_size
- Wait for MTC action to complete (blocking)
- Do NOT forward MTC feedback (keep it simple)
- Return success/failure based on MTC result

**Action terminal states:**
- `abort()` for infrastructure failures (timeout, wrong depth dtype, TF2 failure, etc.)
- `succeed()` with `result.success=False` for valid-but-unsuccessful outcomes (no detection, MTC planning failed, MTC execution failed, etc.)
- `succeed()` with `result.success=True` when cube is successfully picked

## Testing

```bash
# Terminal 1: ML server (in venv)
cd perception/obj_seg_server
source venv/bin/activate
python obj_seg_server.py

# Terminal 2: MoveIt (provides TF tree and move_group for MTC)
ros2 launch mtc_executor_servers moveit.launch.py

# Terminal 3: MTC pick cube server
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py

# Terminal 4: Pick cube robot skill server
colcon build --packages-select robot_skills_interfaces robot_skills_servers
source install/setup.bash
ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py

# Terminal 5: Send test goal
ros2 action send_goal /pick_cube_robot_skill robot_skills_interfaces/action/PickCubeRobotSkill \
  "{prompt: 'red cube', cube_size: 0.04}"

# Expected behavior:
# - Segmentation runs and finds cube
# - Cube perception computes pose in world frame
# - MTC action is called with cube pose
# - Robot picks cube
# - Action succeeds
```