# Find Cube Pipeline Action - Implementation Prompt

## Project Context

Not included. Ask if needed.

## Existing Packages (Reference Only - Do Not Modify Existing Implementations)

- [view_cube_from_ply.py](/src/crl_paper_1/perception/examples/view_cube_from_ply.py)
- [obj_seg_client/client.py](/src/crl_paper_1/perception/obj_seg_client/obj_seg_client/client.py)
- [run_segmentation_server.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/run_segmentation_server.py)
- [RunSegmentation.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/RunSegmentation.action)
- [pipeline_action_implementations/README.md](/src/crl_paper_1/perception/pipeline_action_implementations/README.md)

**[USER: Reference view_cube_from_ply.py as the reference implementation for cube finding logic]**

**[USER: Reference run_segmentation_server.py as the reference implementation for the action server pattern]**

The following packages already exist and are working:
- **obj_seg_client** - Pure Python HTTP client (colcon-discoverable via package.xml)
- **pipeline_action_msgs** - ROS2 action definitions (has `RunSegmentation.action`)
- **pipeline_action_implementations** - ROS2 action servers (has `RunSegmentationServer`)

---

## Task Overview

Create **1 new package** and **edit 2 existing packages**:

1. **NEW: `perception_pipelines`** - Pure Python package (no ROS2 code) containing
   cube finding logic refactored from `view_cube_from_ply.py`

2. **EDIT: `pipeline_action_msgs`** - Add `FindCube.action`

3. **EDIT: `pipeline_action_implementations`** - Add `FindCubeServer` node and launch file

**Do NOT modify any existing files** in `pipeline_action_msgs` or
`pipeline_action_implementations`. Only add new files.

---

## Package Locations

```
crl_paper_1/perception/perception_pipelines/
crl_paper_1/perception/pipeline_action_msgs/
crl_paper_1/perception/pipeline_action_implementations/
```

---

## Package 1 (NEW): perception_pipelines

### Purpose

Pure Python package. No ROS2 dependencies in any Python code. Colcon-discoverable
via `package.xml` only - same pattern as `obj_seg_client`.

Used by:
- `pipeline_action_implementations` (ROS2 action nodes)
- Robot manager (later)
- Non-ROS projects

### Package Structure

```
perception_pipelines/
├── package.xml          # Colcon discoverability only - identical pattern to obj_seg_client
├── setup.py
├── perception_pipelines/
│   ├── __init__.py
│   └── cube_pipeline.py
└── README.md
```

### cube_pipeline.py

Refactor the relevant logic from `view_cube_from_ply.py` into this module.

**What to keep:**
- `Cube` class (pose + cube_size, helper methods)
- The strategy abstract base class pattern
- `CubeFromFirstPlaneStrategy` - infer name and implementation directly from reference code

**What to remove entirely:**
- All visualization code (`view_steps` parameter, `draw_geometries` calls)
- `CubeViewer` class
- `plane_mesh_from_model` function
- Any open3d visualization imports

**Key interface change:**
The strategy `find_cube()` method must accept a `(N, 3) float32 numpy array`
instead of an open3d PointCloud. Convert to open3d internally for RANSAC fitting.

**CubePipeline class:**

Provide a thin wrapper class with a consistent interface:

```python
class CubePipeline:
    def __init__(self, strategy: CubeStrategyBase):
        self.strategy = strategy

    def run(self, points: np.ndarray) -> tuple[bool, Optional[Cube], str]:
        """
        Run cube detection on point cloud.

        Args:
            points: (N, 3) float32 numpy array in camera frame.
                    This is the direct output of obj_seg_client.detect_object().
                    This class has no knowledge of obj_seg_client - the caller
                    is responsible for obtaining the point cloud first.

        Returns:
            (success, cube, message)
        """
```

Validate input (non-empty, correct shape) and return `(False, None, message)` on
failure rather than raising. This matches the return pattern used throughout the project.

---

## Package 2 (EDIT): pipeline_action_msgs

Add one new file only. Do not modify `RunSegmentation.action` or `CMakeLists.txt`
structure - just add the new action to the `rosidl_generate_interfaces` call.

### New File: action/FindCube.action

```
# Goal
string prompt

---

# Result
bool success
string message

---

# Feedback
string status
```

---

## Package 3 (EDIT): pipeline_action_implementations

Add new files only. Do not touch any existing files.

### New Files

```
pipeline_action_implementations/
├── pipeline_action_implementations/
│   └── find_cube_server.py
└── launch/
    └── find_cube.launch.py
```

### find_cube_server.py

Model directly after `run_segmentation_server.py`. The structure, parameter
handling, image synchronization, goal concurrency, and action lifecycle
patterns should be identical. Do not introduce new patterns not present
in the reference implementation.

**Key differences from RunSegmentationServer:**

1. Uses `FindCube` action instead of `RunSegmentation`
2. After successful segmentation, runs `CubePipeline.run(pointcloud)` on the result
3. Publishes `visualization_msgs/Marker` (CUBE type) instead of PointCloud2
4. Has additional `cube_size` parameter (default `0.04`)
5. Republishes last successful marker at `publish_rate` Hz (same pattern as point cloud republish)

**New parameters to add** (same yaml pattern as existing node):
```yaml
find_cube_server:
  ros__parameters:
    segmentation_server_url: "http://localhost:5000"
    rgb_topic: "/k4a/rgb/image_raw"
    depth_topic: "/k4a/depth_to_rgb/image_raw"
    output_topic: "/cube_marker"
    cube_size: 0.04
    publish_rate: 1.0
    image_sync_timeout: 5.0
```

**Marker conversion:**

Convert `Cube` → `visualization_msgs/Marker`:
- `marker.type = Marker.CUBE`
- Position from `cube.get_center()`
- Orientation from `cube.get_rotation()` converted to quaternion
  (use `scipy.spatial.transform.Rotation.from_matrix().as_quat()`)
- Scale from `cube.cube_size` for all three dimensions
- Semi-transparent color (your choice)
- `frame_id` from depth image header (same pattern as PointCloud2 in reference)

**Action terminal state policy** (same as RunSegmentationServer):
- `abort()` for infrastructure/input failures (timeout, wrong depth dtype, exceptions)
- `succeed()` with `result.success=False` for valid-but-empty pipeline outcomes
  (no detections, all filtered, cube pipeline returned None)
- `succeed()` with `result.success=True` when marker is published

### setup.py and package.xml

Add entry point for `find_cube_server` and `exec_depend` on `perception_pipelines`.
Follow the existing patterns exactly.

---

## Build Order

```bash
colcon build --packages-select \
  perception_pipelines \
  pipeline_action_msgs \
  pipeline_action_implementations
```

---

## Testing Workflow

```bash
# Terminal 1: ML server (in venv)
python obj_seg_server.py

# Terminal 2: Launch
ros2 launch pipeline_action_implementations find_cube.launch.py

# Terminal 3: Send goal
ros2 action send_goal /find_cube pipeline_action_msgs/action/FindCube \
  "{prompt: 'small red cube'}"

# Terminal 4: RViz
# Add Marker display → /cube_marker
# Fixed frame: rgb_camera_link
```

---

## Non-Goals

- ❌ Do NOT modify RunSegmentation action or RunSegmentationServer
- ❌ Do NOT add ROS2 imports to perception_pipelines Python code
- ❌ Do NOT include visualization code from view_cube_from_ply.py
- ❌ Do NOT add vision_msgs/BoundingBox3D
- ❌ Do NOT implement additional cube strategies
- ❌ Do NOT add drawer or other pipelines to perception_pipelines
