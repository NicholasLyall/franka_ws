# Pipeline Action Packages - Implementation Prompt

## Project Context


This builds on three already-implemented packages:
- **object_segmentation** - Core ML package (GroundingDINO + SAM2 → masks)
- **obj_seg_server** - Flask HTTP server wrapping object_segmentation
- **obj_seg_client** - Pure Python HTTP client for calling the server

### Refereferences
- [object_segmentation_implementation_prompt_v4.md](/src/crl_paper_1/docs/context/object_segmentation_implementation_prompt_v4.md)
- [object segmentation readme](/src/crl_paper_1/perception/object_segmentation/README.md)
- [obj seg server](/src/crl_paper_1/perception/object_segmentation/README.md)
- [obj seg client](/src/crl_paper_1/perception/obj_seg_client/README.md)

### Purpose of These New Packages

We need a way to visually test the perception pipeline in RViz before integrating
it with the full robot control system. These packages provide ROS2 action servers
that run perception pipelines and publish results for visualization.

They are designed to be extended incrementally:
- Now: Segmentation action (prompt → point cloud)
- Later: Cube perception action (prompt → oriented bounding box)
- Later: Other perception actions as needed

---

## Task Overview

Create two ROS2 packages:

1. **pipeline_action_msgs** - ROS2 interface package (action definitions only)
2. **pipeline_action_implementations** - ROS2 Python implementation package (action servers)

**Package locations:**
```
crl_paper_1/perception/pipeline_action_msgs/
crl_paper_1/perception/pipeline_action_implementations/
```

**For now, implement one action:**
- `RunSegmentation` - Accepts a text prompt, runs object segmentation, publishes
  resulting point cloud. Designed for testing obj_seg_client integration in RViz.

---

## Package 1: pipeline_action_msgs

ROS2 interface package containing only action definitions. No Python code.

### Package Structure

```
pipeline_action_msgs/
├── CMakeLists.txt
├── package.xml
└── action/
    └── RunSegmentation.action
```

### CMakeLists.txt

Standard ROS2 interface package:

```cmake
cmake_minimum_required(VERSION 3.8)
project(pipeline_action_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunSegmentation.action"
  DEPENDENCIES std_msgs sensor_msgs
)

ament_package()
```

### package.xml

```xml
<?xml version="1.0"?>
<package format="3">
  <name>pipeline_action_msgs</name>
  <version>0.1.0</version>
  <description>Action definitions for perception pipeline testing</description>
  <maintainer email="todo@todo.com">todo</maintainer>
  <license>TODO</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>

  <depend>std_msgs</depend>
  <depend>sensor_msgs</depend>

  <member_of_group>rosidl_interface_packages</member_of_group>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

### RunSegmentation.action

```
# Goal: Run segmentation pipeline once for given prompt
string prompt                        # Natural language object description e.g. "small red cube"

---

# Result: Outcome of the single segmentation attempt
bool success                         # True if point cloud was published
string message                       # Description of success or failure reason

---

# Feedback: Status during pipeline execution
string status                        # Human-readable status e.g. "Waiting for camera images..."
```

**Action Lifecycle:**
- Single shot: action server makes one attempt and returns success or failure
- Client must send a new goal to trigger another attempt
- The published point cloud persists (republished at 1Hz) after success until
  a new goal replaces it or the node shuts down

---

## Package 2: pipeline_action_implementations

ROS2 Python package containing action server implementations.

### Package Structure

```
pipeline_action_implementations/
├── setup.py
├── package.xml
├── pipeline_action_implementations/
│   ├── __init__.py
│   └── run_segmentation_server.py    # Action server implementation
├── launch/
│   └── run_segmentation.launch.py    # Launch file
├── config/
│   └── pipeline_action_params.yaml   # ROS2 parameters
└── resource/
    └── pipeline_action_implementations
```

### package.xml

```xml
<?xml version="1.0"?>
<package format="3">
  <name>pipeline_action_implementations</name>
  <version>0.1.0</version>
  <description>ROS2 action server implementations for perception pipeline testing</description>
  <maintainer email="todo@todo.com">todo</maintainer>
  <license>TODO</license>

  <buildtool_depend>ament_python</buildtool_depend>

  <depend>rclpy</depend>
  <depend>pipeline_action_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>message_filters</depend>
  <depend>cv_bridge</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

### ROS2 Parameters

**config/pipeline_action_params.yaml:**

```yaml
run_segmentation_server:
  ros__parameters:
    # obj_seg_server connection
    segmentation_server_url: "http://localhost:5000"

    # Camera topics (defaults for Azure Kinect)
    rgb_topic: "/k4a/rgb/image_raw"
    depth_topic: "/k4a/depth_to_rgb/image_raw"

    # Topic to publish detected object point cloud
    output_topic: "/obj_points"

    # Rate to republish last successful point cloud (Hz)
    publish_rate: 1.0

    # Timeout for waiting on synchronized camera images (seconds)
    image_sync_timeout: 5.0
```

---

## Action Server Implementation

### run_segmentation_server.py

```python
"""
ROS2 action server: accepts a text prompt, runs segmentation once,
publishes resulting point cloud if successful.
"""

import asyncio

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import Image, PointCloud2, PointField
from message_filters import ApproximateTimeSynchronizer, Subscriber
import cv_bridge

from pipeline_action_msgs.action import RunSegmentation
from obj_seg_client import SegmentationClient


class RunSegmentationServer(Node):

    def __init__(self):
        super().__init__('run_segmentation_server')

        # Declare and load parameters
        self.declare_parameter('segmentation_server_url', 'http://localhost:5000')
        self.declare_parameter('rgb_topic', '/k4a/rgb/image_raw')
        self.declare_parameter('depth_topic', '/k4a/depth_to_rgb/image_raw')
        self.declare_parameter('output_topic', '/obj_points')
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('image_sync_timeout', 5.0)

        server_url = self.get_parameter('segmentation_server_url').value
        rgb_topic = self.get_parameter('rgb_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        output_topic = self.get_parameter('output_topic').value
        publish_rate = self.get_parameter('publish_rate').value
        self.image_sync_timeout = self.get_parameter('image_sync_timeout').value

        # obj_seg_client
        self.seg_client = SegmentationClient(server_url=server_url)

        # Check server health once at startup - crash if not reachable
        self.get_logger().info(f'Checking segmentation server at {server_url}...')
        if not self.seg_client.health_check():
            raise RuntimeError(
                f'Segmentation server not reachable at {server_url}. '
                f'Start obj_seg_server before launching this node.'
            )
        self.get_logger().info('Segmentation server is ready.')

        # cv_bridge for converting ROS images to numpy
        self.bridge = cv_bridge.CvBridge()

        # Latest synchronized images (updated by subscriber callback)
        self._latest_rgb = None        # np.ndarray or None
        self._latest_depth = None      # np.ndarray or None
        self._latest_depth_frame = None  # frame_id from depth message header

        # Last successfully detected point cloud (republished at publish_rate)
        self._latest_pointcloud_msg = None  # PointCloud2 or None

        # Goal concurrency tracking - only one goal active at a time
        self._goal_active = False

        # Synchronized image subscribers
        self._setup_image_subscribers(rgb_topic, depth_topic)

        # Point cloud publisher
        self.pc_publisher = self.create_publisher(
            PointCloud2,
            output_topic,
            10
        )

        # Timer to republish last successful point cloud
        self.republish_timer = self.create_timer(
            1.0 / publish_rate,
            self._republish_callback
        )

        # Action server
        self._action_server = ActionServer(
            self,
            RunSegmentation,
            'run_segmentation',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )

        self.get_logger().info(
            f'RunSegmentation action server ready\n'
            f'  Segmentation server: {server_url}\n'
            f'  RGB topic: {rgb_topic}\n'
            f'  Depth topic: {depth_topic}\n'
            f'  Output topic: {output_topic}'
        )

    def _setup_image_subscribers(self, rgb_topic: str, depth_topic: str):
        """Set up synchronized subscribers for RGB and depth images."""
        self.rgb_sub = Subscriber(self, Image, rgb_topic)
        self.depth_sub = Subscriber(self, Image, depth_topic)

        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=10,
            slop=0.1
        )
        self.sync.registerCallback(self._sync_image_callback)

    def _sync_image_callback(self, rgb_msg: Image, depth_msg: Image):
        """Store latest synchronized image pair and depth frame_id."""
        try:
            self._latest_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            self._latest_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            self._latest_depth_frame = depth_msg.header.frame_id
        except Exception as e:
            self.get_logger().warn(f'Image conversion failed: {e}')

    def _republish_callback(self):
        """Republish last successful point cloud for RViz visibility."""
        if self._latest_pointcloud_msg is not None:
            self._latest_pointcloud_msg.header.stamp = self.get_clock().now().to_msg()
            self.pc_publisher.publish(self._latest_pointcloud_msg)

    def _goal_callback(self, goal_request):
        """Accept goal only if no other goal is currently active."""
        if self._goal_active:
            self.get_logger().warn(
                f'Rejecting goal "{goal_request.prompt}" - another goal is already active.'
            )
            return GoalResponse.REJECT
        self.get_logger().info(f'Received goal: prompt="{goal_request.prompt}"')
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        """Accept cancel requests."""
        return CancelResponse.ACCEPT

    async def _execute_callback(self, goal_handle):
        """Execute one segmentation attempt and return result."""
        self._goal_active = True
        prompt = goal_handle.request.prompt
        result = RunSegmentation.Result()
        feedback = RunSegmentation.Feedback()

        try:
            # Step 1: Wait for camera images
            feedback.status = 'Waiting for synchronized camera images...'
            goal_handle.publish_feedback(feedback)

            start = asyncio.get_event_loop().time()
            while self._latest_rgb is None or self._latest_depth is None:
                if asyncio.get_event_loop().time() - start > self.image_sync_timeout:
                    result.success = False
                    result.message = (
                        f'Timed out waiting for camera images after {self.image_sync_timeout}s. '
                        f'Check topics: rgb={self.get_parameter("rgb_topic").value}, '
                        f'depth={self.get_parameter("depth_topic").value}'
                    )
                    goal_handle.abort()
                    return result
                await asyncio.sleep(0.1)

            # Capture current image pair and frame_id
            rgb_image = self._latest_rgb.copy()
            depth_image = self._latest_depth.copy()
            depth_frame_id = self._latest_depth_frame

            # Step 2: Validate depth image format
            # ROS2 /k4a/depth_to_rgb/image_raw is 32FC1 (float32, meters)
            # Anything else is unexpected and should not be silently converted
            if depth_image.dtype != np.float32:
                result.success = False
                result.message = (
                    f'Unexpected depth image dtype: {depth_image.dtype}. '
                    f'Expected float32 (32FC1). '
                    f'Check that the correct depth topic is configured.'
                )
                goal_handle.abort()
                return result

            # Step 3: Run segmentation
            feedback.status = f'Running segmentation for prompt: "{prompt}"...'
            goal_handle.publish_feedback(feedback)

            success, pointcloud, message = self.seg_client.detect_object(
                prompt=prompt,
                rgb_image=rgb_image,
                depth_image=depth_image
            )

            if not success:
                result.success = False
                result.message = f'Segmentation failed: {message}'
                goal_handle.succeed()
                return result

            # Step 4: Convert point cloud to ROS2 message and publish
            feedback.status = 'Publishing point cloud...'
            goal_handle.publish_feedback(feedback)

            pc_msg = self._numpy_to_pointcloud2(pointcloud, depth_frame_id)
            self._latest_pointcloud_msg = pc_msg
            self.pc_publisher.publish(pc_msg)

            result.success = True
            result.message = f'Published point cloud with {len(pointcloud)} points. {message}'
            goal_handle.succeed()
            return result

        finally:
            # Always release the active goal lock
            self._goal_active = False

    def _numpy_to_pointcloud2(self, points: np.ndarray, frame_id: str) -> PointCloud2:
        """
        Convert (N, 3) float32 numpy array to sensor_msgs/PointCloud2.

        Args:
            points: (N, 3) float32 array, XYZ in camera optical frame
            frame_id: TF frame to use in message header (taken from depth image header)

        Returns:
            PointCloud2 message
        """
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id  # From depth image header, e.g. 'rgb_camera_link'

        msg.height = 1
        msg.width = len(points)
        msg.is_dense = False
        msg.is_bigendian = False

        # XYZ fields, 4 bytes each, float32
        msg.fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12   # 3 * 4 bytes
        msg.row_step = msg.point_step * len(points)
        msg.data = points.astype(np.float32).tobytes()

        return msg


def main(args=None):
    rclpy.init(args=args)
    node = RunSegmentationServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Launch File

### launch/run_segmentation.launch.py

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('pipeline_action_implementations')
    default_params = os.path.join(pkg_share, 'config', 'pipeline_action_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to ROS2 parameters file'
        ),

        Node(
            package='pipeline_action_implementations',
            executable='run_segmentation_server',
            name='run_segmentation_server',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
```

---

## setup.py

```python
from setuptools import setup
import os
from glob import glob

package_name = 'pipeline_action_implementations'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='todo',
    maintainer_email='todo@todo.com',
    description='ROS2 action server implementations for perception pipeline testing',
    license='TODO',
    entry_points={
        'console_scripts': [
            'run_segmentation_server = '
            'pipeline_action_implementations.run_segmentation_server:main',
        ],
    },
)
```

---

## Depth Image Handling

The action server receives depth images from the ROS2 topic `/k4a/depth_to_rgb/image_raw`
encoded as `32FC1` (float32, meters). This is exactly what the segmentation server expects.

The action server validates this strictly:

```python
if depth_image.dtype != np.float32:
    # Abort with descriptive error - do NOT silently convert
    result.success = False
    result.message = (
        f'Unexpected depth image dtype: {depth_image.dtype}. '
        f'Expected float32 (32FC1). '
        f'Check that the correct depth topic is configured.'
    )
    goal_handle.abort()
    return result
```

**Why strict validation instead of silent conversion:**
If a uint16 depth image (millimeters) were silently cast to float32, the values
would be treated as meters, placing the point cloud ~1000x further away than
reality. This would be a silent, hard-to-debug scale bug. A clear error message
is preferable.

---

## Testing Workflow

```bash
# Terminal 1: Start segmentation ML server (in venv)
cd perception/obj_seg_server
source venv/bin/activate
python obj_seg_server.py

# Terminal 2: Build and launch action server
# Note: obj_seg_server must be running BEFORE launching - health check happens at startup
source /opt/ros/humble/setup.bash
colcon build --packages-select pipeline_action_msgs pipeline_action_implementations
source install/setup.bash
ros2 launch pipeline_action_implementations run_segmentation.launch.py

# Terminal 3: Send a test goal
ros2 action send_goal /run_segmentation pipeline_action_msgs/action/RunSegmentation \
  "{prompt: 'small red cube'}"

# Terminal 4: Open RViz
rviz2
# Add PointCloud2 display → topic: /obj_points
# Set fixed frame to: rgb_camera_link
```

---

## Implementation Notes

### Point Cloud Frame ID

The point cloud `frame_id` is read directly from the incoming depth image message header
(`depth_msg.header.frame_id`). This means:
- No hardcoded frame names
- Automatically correct for whatever camera driver is running
- For Azure Kinect: will be `rgb_camera_link`
- Future transform logic would use this as the source frame

### Depth Image Validation

The action server expects depth images as `float32` in meters (`32FC1` encoding),
which matches the `/k4a/depth_to_rgb/image_raw` topic directly. If a non-float32
depth image arrives (e.g., `uint16`), the action aborts with a descriptive error
message rather than silently converting. This prevents scale bugs where uint16
millimeter values are incorrectly treated as meters.

### Goal Concurrency

Only one goal is accepted at a time. If a goal arrives while one is active, it is
rejected immediately with a warning log. The `_goal_active` flag is set at the
start of `_execute_callback` and released in a `finally` block to ensure it is
always cleared even if an exception occurs.

### Server Health Check

The segmentation server health check is performed **once at node startup** in
`__init__`. If the server is not reachable at startup, the node raises a
`RuntimeError` and exits. Health is not re-checked on each action call. If the
server goes down after startup, the action will fail with an HTTP connection
error returned from `obj_seg_client`.

### Async Sleep

`await asyncio.sleep(0.1)` is used in the image wait loop. This correctly yields
control to other callbacks (image subscribers) while waiting, which is essential
for the `MultiThreadedExecutor` to continue processing incoming images.

### Image Synchronization

`ApproximateTimeSynchronizer` is used with `slop=0.1` (100ms tolerance).
This handles slight timing differences between RGB and depth topics from the
Azure Kinect driver.

### Future Extensions

When adding new perception actions later (e.g., cube pose estimation):
1. Add new action file to `pipeline_action_msgs/action/`
2. Add new server file to `pipeline_action_implementations/`
3. Add new entry point in `setup.py`
4. Add new launch file or extend existing

No existing code needs to change.

---

## Non-Goals - Do NOT Implement

- ❌ Do NOT implement cube perception or bounding box publishing (next prompt)
- ❌ Do NOT add continuous streaming mode (single-shot action only)
- ❌ Do NOT modify obj_seg_client, obj_seg_server, or object_segmentation packages
- ❌ Do NOT add service interfaces (action only)
- ❌ Do NOT add RViz config files
- ❌ Do NOT add image visualization or debug image publishing
