# pipeline_action_implementations

ROS 2 action server package for perception pipeline testing.

Currently implemented action:
- `/run_segmentation` (`pipeline_action_msgs/action/RunSegmentation`)
- `/find_cube` (`pipeline_action_msgs/action/FindCube`)

## Build required packages

Build these together so message types and Python dependencies resolve correctly:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  obj_seg_client pipeline_action_msgs perception_pipelines pipeline_action_implementations
source install/setup.bash
```

## Run action server for run_segmentation

Start the segmentation HTTP server first (required by this action server):

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

Then in another terminal, run the ROS2 action server:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pipeline_action_implementations run_segmentation.launch.py
```

Optional custom params file:

```bash
ros2 launch pipeline_action_implementations run_segmentation.launch.py \
  params_file:=/home/user/projects/crl/franka_kinect_ws/src/crl_paper_1/perception/pipeline_action_implementations/config/pipeline_action_params.yaml
```

### Example action CLI command

In a third terminal:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 action send_goal /run_segmentation pipeline_action_msgs/action/RunSegmentation \
  "{prompt: 'small red cube'}"
```

If successful, the point cloud is published on `/obj_points` and republished at `publish_rate`.

## Run action server for find_cube

Start the segmentation HTTP server first (required by this action server):

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

Then in another terminal, run the ROS2 action server:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pipeline_action_implementations find_cube.launch.py
```

Optional custom params file:

```bash
ros2 launch pipeline_action_implementations find_cube.launch.py \
  params_file:=/home/crl-1/franka_kinect_ws/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_params.yaml
```

### Example action CLI command

In a third terminal:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 action send_goal /find_cube pipeline_action_msgs/action/FindCube \
  "{prompt: 'small red cube'}"
```

If successful, the point cloud is published on `/cube_marker` and republished at `publish_rate`.

## Run action server for run_segmentation_adjustable

This is a variant of `run_segmentation` with manual point cloud transform parameters for testing and alignment tuning.

Start the segmentation HTTP server first (required by this action server):

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

Then in another terminal, run the ROS2 action server:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pipeline_action_implementations run_segmentation_adjustable.launch.py
```

### Adjustable parameters

Edit `config/run_segmentation_adjustable_params.yaml` to tune transforms:

- **`apply_pc_transform`** (bool, default: `false`) - Enable point cloud transforms
- **`pc_transform_xyz`** (list, default: `[0.0, 0.0, 0.0]`) - Translation in meters (camera frame)
- **`pc_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) - Rotation as roll/pitch/yaw in radians (camera frame)

**Transform pipeline:**
1. Segmentation produces point cloud in camera frame
2. Apply rotation (if `pc_transform_rpy` is non-zero)
3. Apply translation (if `pc_transform_xyz` is non-zero)
4. Publish point cloud in camera frame

**Note:** Point cloud stays in camera frame - no world transform applied.

### Example action CLI command

```bash
ros2 action send_goal /run_segmentation pipeline_action_msgs/action/RunSegmentation \
  "{prompt: 'small red cube'}"
```

## Run action server for find_cube_adjustable

This is a variant of `find_cube` with manual transform parameters for testing and alignment tuning. **Always outputs cube marker in world frame** using TF2.

**Requirements:**
- MoveIt must be running to provide TF tree (`rgb_camera_link` → `world` transform)
- Segmentation HTTP server must be running

Start the segmentation HTTP server:

```bash
cd /path/to/franka_kinect_ws
source .venv/bin/activate
python src/crl_paper_1/perception/obj_seg_server/obj_seg_server.py \
  --config src/crl_paper_1/perception/obj_seg_server/config/server.yaml
```

Start MoveIt (provides TF tree):

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_executor_servers moveit.launch.py
```

Then run the ROS2 action server:

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pipeline_action_implementations find_cube_adjustable.launch.py
```

### Adjustable parameters

Edit `config/find_cube_adjustable_params.yaml` to tune transforms:

**Point cloud adjustments (camera frame):**
- **`apply_pc_transform`** (bool, default: `false`) - Enable point cloud transforms
- **`pc_transform_xyz`** (list, default: `[0.0, 0.0, -0.01]`) - Translation in meters (camera frame)
- **`pc_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) - Rotation as roll/pitch/yaw in radians (camera frame)

**Cube pose adjustments (world frame):**
- **`world_frame`** (string, default: `"world"`) - Target world frame ID
- **`project_to_world_xy`** (bool, default: `true`) - Remove roll/pitch, keep only yaw (gravity-align)
- **`cube_transform_xyz`** (list, default: `[0.0, 0.0, 0.002]`) - Translation in meters (world frame)
- **`cube_transform_rpy`** (list, default: `[0.0, 0.0, 0.0]`) - Rotation as roll/pitch/yaw in radians (world frame)

**Transform pipeline:**
1. Segmentation produces point cloud in camera frame
2. Apply camera-frame point cloud rotation + translation (if enabled)
3. Run cube pipeline (estimates cube pose in camera frame)
4. **Transform cube to world frame using TF2**
5. Project to XY-plane (if `project_to_world_xy` is true)
6. Apply world-frame cube rotation + translation
7. Publish marker in world frame

**Key difference from base `find_cube`:** Output marker is **always in world frame**, not camera frame. This allows proper integration with MoveIt planning in world coordinates.

### Example action CLI command

```bash
ros2 action send_goal /find_cube pipeline_action_msgs/action/FindCube \
  "{prompt: 'small red cube'}"
```

### RViz visualization

To visualize the cube marker in RViz:
1. Set **Fixed Frame** to `world` (not `rgb_camera_link`)
2. Add **Marker** display
3. Set topic to `/cube_marker`
4. The cube should appear at the correct world-frame position
