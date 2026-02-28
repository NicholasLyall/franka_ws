# Object Point Cloud Service - Implementation Context

## Purpose

This component provides object detection and point cloud extraction as a ROS2 service. It accepts a natural language description of an object and returns a cropped point cloud of the detected object. This service is used by the robot manager to locate objects (cubes, drawer handles) before executing manipulation actions.

## Background

We have existing non-ROS Python code that:
- Uses GroundingDINO for open-vocabulary object detection (language description → bounding boxes)
- Uses SAM2 for instance segmentation (bounding box → pixel mask)
- Crops depth images using the mask to generate point clouds
- Has been tested and produces high-quality results for our use cases

**Goal**: Wrap this working pipeline in a ROS2 service interface.

## Scope

**In Scope:**
- ROS2 service definition for object detection requests
- Service server node that runs the detection pipeline
- Multiple selector strategies for choosing among detected objects
- Debug tools for visualizing detections and manual selection
- Launch files for easy startup

**Out of Scope:**
- Action-specific perception logic (cube pose estimation, drawer handle processing)
- Motion planning integration
- State management or object tracking across frames

## Architecture Decisions

### Why a Service (Not a Topic)?

**Decision**: Use a service interface instead of continuous topic publishing.

**Rationale**:
- Object detection is on-demand, triggered by specific robot actions
- Service provides synchronous request/response pattern (robot manager waits for result)
- Avoids unnecessary continuous computation when robot is idle
- Clear success/failure semantics with service responses
- Integrates cleanly with the action-based architecture (robot manager action → perception service → MTC action)

### Service Interface Design

**Package**: `object_pointcloud_msgs`

**Service Definition**: `GetObjectPointCloud.srv`

```
# Request
string prompt                          # Natural language object description (e.g., "small red cube")
string selector_strategy               # "max_confidence", "closest", "manual_debug"
geometry_msgs/Point roi_center         # Optional: region of interest center
float32 roi_radius                     # Optional: only consider detections within radius

---

# Response
bool success                           # Detection succeeded
string message                         # Error message or info
sensor_msgs/PointCloud2 pointcloud     # Cropped point cloud
float32 confidence                     # Detection confidence score
geometry_msgs/Point centroid           # Optional: 3D centroid of point cloud
int32 num_points                       # Optional: Number of points in cloud
```

**Design Choices**:
- `prompt`: Natural language is more flexible than predefined object types, works well with GroundingDINO
- `selector_strategy`: Swappable selection logic (important for debugging and different scenarios)
- `roi_center/radius`: Optional spatial filtering to prefer nearby objects or exclude far ones
- `confidence`: Returned for downstream decision-making (robot manager can reject low confidence)
- `centroid`: Pre-computed for convenience, avoids recomputation by callers
- `num_points`: Quick sanity check (empty point clouds indicate failure)

### Node Architecture

**Package**: `object_pointcloud_server`

**Single Node Design**: One node handles the entire pipeline.

```
ObjectPointCloudServer Node
│
├── Service Server: /detect_object
│   └── Callbacks process requests
│
├── Detection Pipeline
│   ├── GroundingDINO (text → bounding boxes)
│   ├── SAM2 (boxes → segmentation masks)
│   └── Depth Processing (mask → point cloud)
│
├── Selector Strategies (pluggable)
│   ├── MaxConfidenceSelector
│   ├── ClosestToROISelector (Skip)
│   └── ManualDebugSelector
│
└── Optional: Debug Publisher
    └── Publishes visualization markers/images
```

**Why Single Node**:
- Pipeline steps are tightly coupled (SAM2 needs GroundingDINO output)
- Entire process is fast enough to run synchronously (~1-2 seconds)
- Simpler deployment and debugging
- All heavy models loaded once at startup

### Selector Strategies

**Purpose**: Handle cases where multiple objects match the description.

**Strategy Interface**:
```python
class SelectorStrategy:
    def select(self, detections: List[Detection], 
               roi_center: Optional[Point], 
               roi_radius: Optional[float]) -> Detection:
        """Select one detection from candidates."""
        pass
```

**Implementations**:

1. **MaxConfidenceSelector** (Default)
   - Picks detection with highest confidence score
   - Simple, works well when one object clearly matches
   - Use case: "small red cube" when only one red cube is visible

2. **ClosestToROISelector** (Skip for now)
   - Picks detection closest to roi_center
   - Use case: Robot workspace has multiple cubes, want the nearest one
   - Requires roi_center to be provided in request

3. **ManualDebugSelector** (skip if complex)
   - Publishes image with all detections labeled with IDs
   - Waits for user input (ROS2 parameter or service call)
   - Returns user-selected detection
   - Use case: Debugging when autonomous selection fails

**Configuration**: Strategy is selected via `selector_strategy` field in service request.

### Error Handling

**Service should fail gracefully and return informative messages**:

```python
# Success cases
success=True, message="Detected 'red cube' with 0.89 confidence"

# Failure cases
success=False, message="No objects detected matching 'red cube'"
success=False, message="Detection confidence 0.42 below threshold 0.5"
success=False, message="Point cloud empty after masking"
success=False, message="Invalid depth data in region"
```

**Robot manager uses these to decide**: retry, skip action, return failure to agent.

## Package Structure

### object_pointcloud_msgs/

```
object_pointcloud_msgs/
├── CMakeLists.txt
├── package.xml
└── srv/
    └── GetObjectPointCloud.srv
```

**Dependencies**: geometry_msgs, sensor_msgs

### object_pointcloud_server/

```
object_pointcloud_server/
├── setup.py
├── package.xml
├── object_pointcloud_server/
│   ├── __init__.py
│   ├── object_pointcloud_server_node.py      # Main service server node
│   ├── detection_pipeline.py                 # GroundingDINO + SAM2 logic
│   ├── selectors/
│   │   ├── __init__.py
│   │   ├── base_selector.py
│   │   ├── max_confidence_selector.py
│   │   ├── closest_selector.py
│   │   └── manual_debug_selector.py
│   └── utils/
│       ├── __init__.py
│       ├── depth_processing.py               # Mask → point cloud conversion
│       └── visualization.py                  # Debug image generation
├── launch/
│   └── object_pointcloud_server.launch.py
├── config/
│   └── detection_params.yaml                 # Model paths, thresholds, etc.
└── test/
    └── test_detection_pipeline.py            # Unit tests for pipeline
```

**Key Files**:

- `object_pointcloud_server_node.py`: ROS2 node that runs service server, loads models at startup, handles service callbacks
- `detection_pipeline.py`: Wraps existing non-ROS GroundingDINO/SAM2 code, no ROS dependencies in this file
- `selectors/`: Strategy pattern implementation for object selection
- `depth_processing.py`: Converts segmentation mask + depth image → PointCloud2 message

## Parameters and Configuration

**ROS2 Parameters** (in `detection_params.yaml`):

```yaml
object_pointcloud_server:
  ros__parameters:
    # Model paths
    groundingdino_config: "path/to/config.py"
    groundingdino_weights: "path/to/weights.pth"
    sam2_checkpoint: "path/to/sam2_checkpoint.pth"
    sam2_model_cfg: "sam2_hiera_l.yaml"
    
    # Detection parameters
    box_threshold: 0.35                # Min confidence for bounding box
    text_threshold: 0.25               # Text similarity threshold
    min_confidence: 0.5                # Reject detections below this
    
    # Point cloud parameters
    min_points: 50                     # Min points for valid cloud
    max_depth: 2.0                     # Ignore depth beyond (meters)
    
    # Debug options
    publish_debug_images: false        # Publish annotated images
    debug_image_topic: "/detection_debug"
```

## Topics and Services

**Services Provided**:
- `/detect_object` (object_pointcloud_msgs/srv/GetObjectPointCloud)

**Topics Published** (Optional, for debugging):
- `/detection_debug/image` (sensor_msgs/Image) - Annotated RGB with bounding boxes
- `/detection_debug/mask` (sensor_msgs/Image) - Binary segmentation mask
- `/detection_debug/pointcloud` (sensor_msgs/PointCloud2) - Result for visualization

**Topics Subscribed**: None
- Service operates on images provided in request (from robot manager)
- Alternative design: Subscribe to camera topics, but service request-response is cleaner

## Integration Notes

**How Robot Manager Uses This Service**:

1. Robot manager receives action request (e.g., PickCube with color="red")
2. Constructs language prompt: "small red cube"
3. Calls `/detect_object` service with prompt
4. Service returns cropped point cloud
5. Robot manager passes point cloud to action-specific perception (cube pose estimator)
6. Pose is sent to MTC executor

**Example Service Call** (Python):

```python
from object_pointcloud_msgs.srv import GetObjectPointCloud

# Create client
client = self.create_client(GetObjectPointCloud, '/detect_object')

# Prepare request
request = GetObjectPointCloud.Request()
request.prompt = "small red cube"
request.selector_strategy = "max_confidence"

# Call service
future = client.call_async(request)
response = await future

if response.success:
    # Use response.pointcloud
    self.process_pointcloud(response.pointcloud)
else:
    # Handle failure
    self.get_logger().error(f"Detection failed: {response.message}")
```

## Testing Strategy

**Unit Tests** (non-ROS):
- Test detection pipeline with sample images
- Test selector strategies with mock detections
- Test depth processing with synthetic data

**Integration Tests** (ROS2):
- Launch service node
- Send test requests with known objects
- Verify point cloud quality
- Test failure modes (no detections, bad depth data)

**Manual Testing**:
- Use `ros2 service call` from command line
- Verify with RViz visualization
- Test all selector strategies
- Test with actual robot camera feeds

## Dependencies

**Python Packages**:
- groundingdino
- segment-anything-2 (SAM2)
- torch
- opencv-python
- numpy
- open3d (optional, for point cloud processing)

**ROS2 Packages**:
- rclpy
- sensor_msgs
- geometry_msgs
- cv_bridge (for image conversions)

## Implementation Notes

*This section will be filled with specific implementation details from existing non-ROS code.*

### Object Segmentation (Example Code):

[segmenter demo](/src/crl_paper_1/perception/examples/cube_segmenter.py) is a working non-ROS demo for finding objects and producing masks. the cube segmenter class performs open‑vocabulary object detection and segmentation. Its name is confusing because it works for all open vocab objects, not just cubes. For example it was tested with segmenting drawer handles. The script to run the demo is [test_segmenter_offline.py](/src/crl_paper_1/perception/examples/test_segmenter_offline.py). 

Some more docs: [QUICKSTART_SEGMENTER](/src/crl_paper_1/perception/examples/QUICKSTART_SEGMENTER.md), [README_SEGMENTER](/src/crl_paper_1/perception/examples/README_SEGMENTER.md), [requirements_segmenter](/src/crl_paper_1/perception/examples/requirements_segmenter.txt), and [SETUP](/src/crl_paper_1/perception/examples/setup.md).

### Point Cloud Cropping (Example Code):

[test_depth_mask_alignment](/src/crl_paper_1/perception/examples/test_depth_mask_alignment.py) is the code that crops the pointcloud using the mask and depth image. It crops the point cloud by applying the mask to the depth image, converting the masked depth pixels into 3D points using the camera intrinsics, and then saving the resulting point cloud to a file (e.g., a PLY format). Docs are in [README_DEPTH_TESTING](/src/crl_paper_1/perception/examples/README_DEPTH_TESTING.md).
