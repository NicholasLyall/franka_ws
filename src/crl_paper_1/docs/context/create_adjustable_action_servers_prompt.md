# Task: Create Adjustable Action Servers with Perception Tuning Features

## Objective

Create two NEW action server nodes that are variants of the existing `run_segmentation_server.py` and `find_cube_server.py`, but with additional tuning parameters for testing:

1. Manual point cloud transform (camera frame) - translation + rotation
2. Cube transform to world frame + optional projection to XY-plane
3. Manual cube pose adjustment (world frame) - translation + rotation

These are temporary tuning tools to work around small alignment issues while we focus on getting the full pipeline working. The robot_skills_server will later use these servers and add MTC action calls.

## Context

**Current situation:**
- Object point clouds have a small downward translation in camera frame (unknown cause)
- Cube Z-axis orientation from perception is not perfectly gravity-aligned
- We want to test the full pipeline without stopping to debug these small issues

**Workaround strategy:**
- Manual transform to fix point cloud alignment
- Project cube to world XY-plane (use only position XY + yaw, ignore roll/pitch)
- Optional position offset for safety margins

## Reference Files

- [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/run_segmentation_server.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/run_segmentation_server.py)
- [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server.py)

These are the base implementations to copy and modify.

## New Files to Create

**6 new files total. No edits to existing files.**

```
pipeline_action_implementations/
├── pipeline_action_implementations/
│   ├── run_segmentation_server.py              # Existing - DO NOT MODIFY
│   ├── find_cube_server.py                     # Existing - DO NOT MODIFY
│   ├── run_segmentation_server_adjustable.py  # NEW
│   └── find_cube_server_adjustable.py          # NEW
├── launch/
│   ├── run_segmentation.launch.py              # Existing - DO NOT MODIFY
│   ├── find_cube.launch.py                     # Existing - DO NOT MODIFY
│   ├── run_segmentation_adjustable.launch.py  # NEW
│   └── find_cube_adjustable.launch.py          # NEW
└── config/
    ├── run_segmentation_params.yaml            # Existing - DO NOT MODIFY
    ├── find_cube_params.yaml                   # Existing - DO NOT MODIFY
    ├── run_segmentation_adjustable_params.yaml # NEW
    └── find_cube_adjustable_params.yaml        # NEW
```

## Task 1: run_segmentation_server_adjustable.py

Copy `run_segmentation_server.py` and add the following modifications:

### New Dependencies

Add to imports:
```python
from scipy.spatial.transform import Rotation
```

**Note:** TF2 is NOT needed for this server. Point cloud stays in camera frame.

### Node Name

Change node name:
```python
super().__init__("run_segmentation_server_adjustable")
```

### New Parameters

Add these parameter declarations in `__init__`:
```python
# Point cloud transform (camera frame) - translation + rotation
self.declare_parameter('apply_pc_transform', False)
self.declare_parameter('pc_transform_xyz', [0.0, 0.0, 0.0])  # Translation in meters
self.declare_parameter('pc_transform_rpy', [0.0, 0.0, 0.0])  # Roll, pitch, yaw in radians
```

### Point Cloud Transform Logic

In `_execute_callback`, after successful segmentation, add:

```python
# Apply optional point cloud transform (camera frame only)
if self.get_parameter('apply_pc_transform').value:
    xyz = np.array(self.get_parameter('pc_transform_xyz').value, dtype=np.float32)
    rpy = np.array(self.get_parameter('pc_transform_rpy').value, dtype=np.float32)
    
    # Apply rotation if specified
    if np.any(rpy != 0.0):
        R = Rotation.from_euler('xyz', rpy).as_matrix()
        pointcloud = (R @ pointcloud.T).T
        self.get_logger().debug(f'Applied PC rotation (rpy): {rpy}')
    
    # Apply translation
    if np.any(xyz != 0.0):
        pointcloud = pointcloud + xyz
        self.get_logger().debug(f'Applied PC translation: {xyz}')
```

**Pipeline ends here:** Point cloud is published in camera frame (`depth_frame_id`). No world frame transform.

## Task 2: find_cube_server_adjustable.py

Copy `find_cube_server.py` and add modifications:

### New Dependencies

Add to imports:
```python
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation
```

### Node Name

Change node name:
```python
super().__init__("find_cube_server_adjustable")
```

### TF2 Setup

Add to `__init__` after other initialization:
```python
# TF2 for world frame transforms
self.tf_buffer = Buffer()
self.tf_listener = TransformListener(self.tf_buffer, self)
```

### Parameters

Add these parameter declarations in `__init__`:
```python
# Point cloud transform (camera frame) - same as run_segmentation_adjustable
self.declare_parameter('apply_pc_transform', False)
self.declare_parameter('pc_transform_xyz', [0.0, 0.0, 0.0])
self.declare_parameter('pc_transform_rpy', [0.0, 0.0, 0.0])

# Cube pose adjustments (world frame)
self.declare_parameter('world_frame', 'world')
self.declare_parameter('project_to_world_xy', True)  # Default true - remove roll/pitch
self.declare_parameter('cube_transform_xyz', [0.0, 0.0, 0.0])  # Translation in meters
self.declare_parameter('cube_transform_rpy', [0.0, 0.0, 0.0])  # Roll, pitch, yaw in radians
```

### Point Cloud Transform Logic

In `_execute_callback`, after successful segmentation, add the same point cloud transform logic as Task 1:

```python
# Apply optional point cloud transform (camera frame only)
if self.get_parameter('apply_pc_transform').value:
    xyz = np.array(self.get_parameter('pc_transform_xyz').value, dtype=np.float32)
    rpy = np.array(self.get_parameter('pc_transform_rpy').value, dtype=np.float32)
    
    # Apply rotation if specified
    if np.any(rpy != 0.0):
        R = Rotation.from_euler('xyz', rpy).as_matrix()
        pointcloud = (R @ pointcloud.T).T
        self.get_logger().debug(f'Applied PC rotation (rpy): {rpy}')
    
    # Apply translation
    if np.any(xyz != 0.0):
        pointcloud = pointcloud + xyz
        self.get_logger().debug(f'Applied PC translation: {xyz}')
```

### Cube Transform and Projection Logic

In `_execute_callback`, after getting cube from pipeline, add:

```python
# ALWAYS transform cube to world frame
world_frame = self.get_parameter('world_frame').value
cube_world = self._transform_cube_to_world(cube, depth_frame_id, world_frame)
if cube_world is None:
    result.success = False
    result.message = f'Failed to transform cube from {depth_frame_id} to {world_frame}'
    goal_handle.abort()
    return result
cube = cube_world
target_frame = world_frame

# Optional: Project to world XY-plane (remove roll/pitch, keep yaw)
if self.get_parameter('project_to_world_xy').value:
    cube = self._project_cube_to_xy_plane(cube)
    self.get_logger().debug('Projected cube to world XY-plane')

# Apply cube pose adjustments (world frame)
xyz = np.array(self.get_parameter('cube_transform_xyz').value, dtype=np.float32)
rpy = np.array(self.get_parameter('cube_transform_rpy').value, dtype=np.float32)

# Apply rotation if specified
if np.any(rpy != 0.0):
    R = Rotation.from_euler('xyz', rpy).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R
    cube = cube.transform(T)
    self.get_logger().debug(f'Applied cube rotation (rpy): {rpy}')

# Apply translation
if np.any(xyz != 0.0):
    cube.pose[:3, 3] += xyz
    self.get_logger().debug(f'Applied cube translation: {xyz}')
```

**Update marker creation call:**
```python
marker = self._cube_to_marker(cube=cube, frame_id=world_frame)
```

### Helper Method: Transform Cube

```python
def _transform_cube_to_world(self, cube, source_frame: str, target_frame: str):
    """
    Transform cube pose from source frame to target frame using TF2.
    
    Args:
        cube: Cube object from perception_pipelines
        source_frame: Source frame ID (camera frame)
        target_frame: Target frame ID (world frame)
        
    Returns:
        New Cube object in target frame, or None if transform fails
    """
    try:
        # Lookup transform with timeout
        transform = self.tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=1.0)
        )
        
        # Extract transform components
        trans = transform.transform.translation
        rot = transform.transform.rotation
        
        # Build 4x4 transform matrix
        R = Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]).as_matrix()
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [trans.x, trans.y, trans.z]
        
        # Apply transform using cube's transform method
        return cube.transform(T)
        
    except Exception as e:
        self.get_logger().error(f'Cube TF2 transform failed: {e}')
        return None
```

### Helper Method: Project to XY-Plane

```python
def _project_cube_to_xy_plane(self, cube):
    """
    Project cube orientation to world XY-plane (gravity-aligned).
    
    Removes roll and pitch, keeps yaw and position unchanged.
    
    Args:
        cube: Cube object in world frame
        
    Returns:
        New Cube object with projected orientation
    """
    # Extract current rotation and position
    R = cube.get_rotation()
    position = cube.get_center()
    
    # Decompose to euler angles (XYZ intrinsic)
    rot = Rotation.from_matrix(R)
    euler = rot.as_euler('xyz', degrees=False)
    
    # Keep only yaw (Z rotation), zero out roll and pitch
    yaw = euler[2]
    R_projected = Rotation.from_euler('z', yaw).as_matrix()
    
    # Build new pose matrix
    pose = np.eye(4)
    pose[:3, :3] = R_projected
    pose[:3, 3] = position
    
    # Import Cube class
    from perception_pipelines.cube_pipeline import Cube
    return Cube(pose, cube.cube_size)
```

## Task 3: Launch Files

Create `run_segmentation_adjustable.launch.py`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('pipeline_action_implementations')
    default_params = os.path.join(pkg_share, 'config', 'run_segmentation_adjustable_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to ROS2 parameters file'
        ),

        Node(
            package='pipeline_action_implementations',
            executable='run_segmentation_server_adjustable',
            name='run_segmentation_server_adjustable',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
```

Create `find_cube_adjustable.launch.py` with similar structure (change executable, node name, and params file to use `find_cube_adjustable`).

## Task 4: Parameter Files

Create `run_segmentation_adjustable_params.yaml`:

```yaml
run_segmentation_server_adjustable:
  ros__parameters:
    segmentation_server_url: "http://localhost:5000"
    rgb_topic: "/k4a/rgb/image_raw"
    depth_topic: "/k4a/depth_to_rgb/image_raw"
    output_topic: "/obj_points"
    publish_rate: 1.0
    image_sync_timeout: 5.0
    
    # Point cloud adjustments (camera frame)
    apply_pc_transform: false
    pc_transform_xyz: [0.0, 0.0, 0.0]  # [x, y, z] in meters
    pc_transform_rpy: [0.0, 0.0, 0.0]  # [roll, pitch, yaw] in radians
```

Create `find_cube_adjustable_params.yaml`:

```yaml
find_cube_server_adjustable:
  ros__parameters:
    segmentation_server_url: "http://localhost:5000"
    rgb_topic: "/k4a/rgb/image_raw"
    depth_topic: "/k4a/depth_to_rgb/image_raw"
    output_topic: "/cube_marker"
    cube_size: 0.04
    publish_rate: 1.0
    image_sync_timeout: 5.0
    
    # Point cloud adjustments (camera frame)
    apply_pc_transform: false
    pc_transform_xyz: [0.0, 0.0, -0.01]  # Example: shift up 1cm
    pc_transform_rpy: [0.0, 0.0, 0.0]    # [roll, pitch, yaw] in radians
    
    # Cube pose adjustments (world frame)
    world_frame: "world"
    project_to_world_xy: true             # Remove roll/pitch, keep yaw
    cube_transform_xyz: [0.0, 0.0, 0.002] # Small lift for safety
    cube_transform_rpy: [0.0, 0.0, 0.0]   # Adjust orientation if needed
```

## Task 5: setup.py Updates

Add new entry points:

```python
entry_points={
    'console_scripts': [
        'run_segmentation_server = '
            'pipeline_action_implementations.run_segmentation_server:main',
        'run_segmentation_server_adjustable = '
            'pipeline_action_implementations.run_segmentation_server_adjustable:main',
        'find_cube_server = '
            'pipeline_action_implementations.find_cube_server:main',
        'find_cube_server_adjustable = '
            'pipeline_action_implementations.find_cube_server_adjustable:main',
    ],
},
```

## Task 6: package.xml Updates

Add TF2 dependencies if not already present:

```xml
<depend>tf2_ros</depend>
<depend>tf2_geometry_msgs</depend>
```

## Testing

```bash
# Build
colcon build --packages-select pipeline_action_implementations

# Terminal 1: ML server
python obj_seg_server.py

# Terminal 2: Launch MoveIt (provides TF tree for world frame transform)
ros2 launch mtc_executor_servers moveit.launch.py

# Terminal 3: Launch adjustable cube server
ros2 launch pipeline_action_implementations find_cube_adjustable.launch.py

# Terminal 4: Send goal
ros2 action send_goal /find_cube pipeline_action_msgs/action/FindCube \
  "{prompt: 'red cube'}"

# Terminal 5: RViz
# Add Marker display → /cube_marker
# Fixed frame: world (not rgb_camera_link)
# Verify cube appears in world frame at correct position
```

**Key testing points:**
- Point cloud from `run_segmentation_adjustable` publishes in camera frame
- Cube marker from `find_cube_adjustable` publishes in world frame
- Adjust parameters in yaml files and relaunch to tune transforms
- TF tree must be available (MoveIt launch provides this)

## Important Notes

- **6 new files total. Do NOT modify existing `run_segmentation_server.py` or `find_cube_server.py`**
- The adjustable versions are for testing and tuning only
- All transform parameters default to disabled/zero (no transforms applied by default)

### Pipeline Summary

**run_segmentation_server_adjustable:**
1. Get point cloud from segmentation (camera frame)
2. Apply optional camera frame transform (rotation + translation)
3. Publish point cloud (camera frame) ← **Pipeline ends here**

**find_cube_server_adjustable:**
1. Get point cloud from segmentation (camera frame)
2. Apply optional camera frame transform (rotation + translation)
3. Run cube pipeline on adjusted point cloud
4. Get cube (camera frame)
5. **Always transform cube to world frame** (requires TF tree)
6. Optional: Project to world XY-plane (remove roll/pitch, keep yaw)
7. Apply cube transform (rotation + translation, world frame)
8. Publish marker (world frame) ← **Pipeline ends here**

**robot_skills_server (future):**
- Will call `find_cube_server_adjustable` (or similar logic)
- Convert cube result to MTC pick action format
- Call MTC executor
- Return full action result

### Frame Requirements

- `run_segmentation_server_adjustable` does NOT need world frame (no TF2 required)
- `find_cube_server_adjustable` DOES need world frame (requires moveit.launch.py running)
- TF tree provides `rgb_camera_link` → `world` transform

## Non-Goals

- ❌ Do NOT add these features to the existing clean servers
- ❌ Do NOT add GUI tools or interactive tuning
- ❌ Do NOT add automatic alignment detection
- ❌ Do NOT add world frame transform to run_segmentation_adjustable
