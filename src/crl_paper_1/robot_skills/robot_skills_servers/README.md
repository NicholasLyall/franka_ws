# robot_skills_servers

ROS 2 action server package for robot skill pipelines. Each robot skill chains a perception pipeline with an MTC executor action to perform a complete manipulation task.

Currently implemented:
- `/pick_cube_robot_skill` (`robot_skills_interfaces/action/PickCubeRobotSkill`)
- `/stack_cube_robot_skill` (`robot_skills_interfaces/action/StackCubeRobotSkill`)

## Build

Build these together so message types and Python dependencies resolve correctly:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  robot_skills_interfaces mtc_executor_interfaces \
  obj_seg_client perception_pipelines robot_skills_servers
source install/setup.bash
```

## pick_cube_robot_skill server

### Prerequisites

1. **Segmentation HTTP server** must be running:

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

2. **MoveIt** must be running (provides TF tree for camera → world transform):

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py
```

3. **MTC pick cube server** must be running:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py
```

### Launch the robot skill server

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py
```

Optional custom params file:

```bash
ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py \
  params_file:=/path/to/custom_params.yaml
```

### Example action CLI command

```bash
ros2 action send_goal /pick_cube_robot_skill robot_skills_interfaces/action/PickCubeRobotSkill \
  "{prompt: 'small red cube', cube_size: 0.04}"
```

### Pipeline stages

1. Wait for synchronized RGB + depth camera images
2. Run segmentation with text prompt
3. Apply optional point cloud transforms (camera frame)
4. Run cube detection pipeline
5. Transform cube pose to world frame (TF2)
6. Apply optional cube pose adjustments (world frame)
7. Call MTC pick cube action with world-frame pose
8. Return success/failure result

### Adjustable parameters

Edit `config/pick_cube_robot_skill_params.yaml` to tune:

**Point cloud adjustments (camera frame):**
- **`apply_pc_transform`** (bool, default: `true`) — Enable point cloud transforms
- **`pc_transform_xyz`** (list, default: `[0.0, -0.007, 0.0]`) — Translation in meters
- **`pc_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) — Rotation as roll/pitch/yaw in radians

**Cube pose adjustments (world frame):**
- **`world_frame`** (string, default: `"world"`) — Target world frame ID
- **`project_to_world_xy`** (bool, default: `true`) — Remove roll/pitch, keep only yaw
- **`cube_transform_xyz`** (list, default: `[0.0, 0.0, 0.0]`) — Translation in meters
- **`cube_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) — Rotation as roll/pitch/yaw in radians

**MTC action parameters:**
- **`mtc_pick_cube_action_name`** (string, default: `"/mtc_pick_cube"`) — MTC action server name
- **`mtc_action_timeout`** (float, default: `120.0`) — Timeout in seconds for MTC execution

## stack_cube_robot_skill server

### Prerequisites

1. **Segmentation HTTP server** must be running:

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

2. **MoveIt** must be running (provides TF tree for camera → world transform):

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py
```

3. **MTC place cube server** must be running:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py
```

### Launch the robot skill server

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_skills_servers stack_cube_robot_skill.launch.py
```

Optional custom params file:

```bash
ros2 launch robot_skills_servers stack_cube_robot_skill.launch.py \
  params_file:=/path/to/custom_params.yaml
```

### Example action CLI command

```bash
ros2 action send_goal /stack_cube_robot_skill robot_skills_interfaces/action/StackCubeRobotSkill \
  "{prompt: 'blue cube', base_cube_size: 0.04, picked_cube_size: 0.04}"
```

### Pipeline stages

1. Wait for synchronized RGB + depth camera images
2. Run segmentation with text prompt (base cube)
3. Apply optional point cloud transforms (camera frame)
4. Run cube detection pipeline using `base_cube_size`
5. Transform cube pose to world frame (TF2)
6. Project to world XY plane (optional), then add stacking Z-offset
7. Apply optional cube pose adjustments (world frame)
8. Call MTC place cube action with world-frame place pose
9. Return success/failure result

### Adjustable parameters

Edit `config/stack_cube_robot_skill_params.yaml` to tune:

**Point cloud adjustments (camera frame):**
- **`apply_pc_transform`** (bool, default: `true`) — Enable point cloud transforms
- **`pc_transform_xyz`** (list, default: `[0.0, -0.007, 0.0]`) — Translation in meters
- **`pc_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) — Rotation as roll/pitch/yaw in radians

**Cube pose adjustments (world frame):**
- **`world_frame`** (string, default: `"world"`) — Target world frame ID
- **`project_to_world_xy`** (bool, default: `true`) — Remove roll/pitch, keep only yaw
- **`cube_transform_xyz`** (list, default: `[0.0, 0.0, 0.0]`) — Translation in meters
- **`cube_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) — Rotation as roll/pitch/yaw in radians

**MTC action parameters:**
- **`mtc_place_cube_action_name`** (string, default: `"/mtc_place_cube"`) — MTC action server name
- **`mtc_action_timeout`** (float, default: `120.0`) — Timeout in seconds for MTC execution
