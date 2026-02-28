# BGRA Format Problem: Azure Kinect + aruco_opencv

## The Goal
Run aruco_opencv to detect an ArUco board (5X5_250, 51mm markers, 3×4 grid) from the Azure
Kinect camera, as the first step toward hand-eye calibration on the Franka Panda robot.

---

## The Problem

**Azure Kinect publishes images in BGRA (4-channel) format.**
**aruco_opencv requires images in BGR or grayscale (3-channel or 1-channel).**

aruco_opencv crashes immediately with:
```
OpenCV(4.5.4) ./contrib/modules/aruco/src/aruco.cpp:107: error: (-215:Assertion failed)
_in.type() == CV_8UC1 || _in.type() == CV_8UC3 in function '_convertToGrey'
```

The Kinect driver also publishes with **RELIABLE + TRANSIENT_LOCAL** QoS — a stricter profile
than most ROS2 nodes expect — which compounds the problem.

---

## What We Tried

### Attempt 1: image_proc node
- Run `image_proc` in the `/k4a/rgb` namespace to rectify and reformat images.
- **Why it failed:** `image_proc` uses `image_transport` internally, which subscribes with
  BEST_EFFORT + VOLATILE QoS. The Kinect publishes RELIABLE + TRANSIENT_LOCAL, so there is
  a QoS mismatch and image_proc receives 0 images (warns: "Topics not synchronized").

### Attempt 2: QoS override parameters on image_proc
- Added `qos_overrides./k4a/rgb/image_raw.subscription.reliability: reliable` etc. as node
  parameters in the launch file.
- **Why it failed:** `image_transport` subscriptions ignore node-level QoS override parameters.
  The subscribers still showed BEST_EFFORT + VOLATILE in `ros2 topic info --verbose`.

### Attempt 3: image_transport republish (CLI remapping)
- Run `ros2 run image_transport republish compressed raw` with `--ros-args -r in:=...`
- **Why it failed:** The `in:=` remapping puts the subscription at `/in/compressed` instead of
  the intended `/k4a/rgb/image_raw/compressed`. Confirmed via `ros2 topic list`.

### Attempt 4: image_transport republish (launch file remappings)
- Used `remappings=[('in/compressed', '/k4a/rgb/image_raw/compressed'), ('out', '/k4a/rgb/image_bgr')]`
  inside a `Node(...)` in `perception_pipeline.launch.py`.
- **Why it failed:** The republish node crashes with exit code **-11 (segfault)** shortly after
  starting. Root cause unknown — possibly a QoS incompatibility inside `image_transport republish`
  itself when connecting to the Kinect's RELIABLE+TRANSIENT_LOCAL publisher.

---

## Current State

- Kinect driver runs fine, publishes on `/k4a/rgb/image_raw` (BGRA) and `/k4a/rgb/camera_info`.
- aruco_opencv is configured correctly (5X5_250, 0.051m, publish_tf=true).
- The only blocker is delivering a BGR (3-channel) image to aruco_opencv.

---

## The Fix (Pending)

Write a small Python ROS2 node (`bgra_to_bgr_node.py`) that:
1. Subscribes to `/k4a/rgb/image_raw` with **RELIABLE + TRANSIENT_LOCAL** QoS (matching the
   Kinect exactly, so messages are actually received).
2. Uses `cv_bridge` to convert BGRA → BGR.
3. Publishes the BGR image on `/k4a/rgb/image_bgr`.

Then update `perception_pipeline.launch.py` to launch this node instead of `image_transport republish`.

This node goes in:
`nicholasPercep/franka_kinect_ws/src/perception/perception_launch/scripts/bgra_to_bgr_node.py`

And must be registered in `CMakeLists.txt`:
```cmake
install(PROGRAMS scripts/bgra_to_bgr_node.py
  DESTINATION lib/${PROJECT_NAME}
)
```

And `package.xml` needs runtime deps added:
```xml
<exec_depend>rclpy</exec_depend>
<exec_depend>sensor_msgs</exec_depend>
<exec_depend>cv_bridge</exec_depend>
```

---

## After the Fix: Calibration Steps

Once aruco detects the board:
1. Verify green marker outlines appear in rqt_image_view on `/aruco_tracker/debug`
2. Launch MoveIt + moveit2_calibration (HandEyeCalibration RViz plugin)
   - `ros2 launch franka_moveit_config moveit_real_arm_platform.launch.py robot_ip:=192.168.1.162 load_camera:=false load_gripper:=true`
   - RViz plugin frames: Sensor=`rgb_camera_link`, Object=`aruco_marker_0`, EEF=`panda_hand`, Base=`panda_link0`
3. Move robot to 15–20 distinct poses, take a sample at each
4. Solve → get camera→robot transform
5. Update `kinect_calib.launch.py` with the new result

---

## Key Files
| File | Purpose |
|------|---------|
| `perception_launch/launch/perception_pipeline.launch.py` | Main single-file launcher (kinect + converter + aruco) |
| `perception_launch/launch/kinect_calib.launch.py` | Static transform for camera→robot after calibration |
| `perception_launch/launch/handeye_calibrate.launch.py` | Uses easy_handeye2 — NOT used (friend used moveit2_calibration) |
| `calibration/boards/board_3x4_5x5_250.yaml` | ArUco board spec: 5X5_250, 51mm, 3×4, id 0 |
| `franka_moveit_config/launch/moveit_real_arm_platform.launch.py` | Needs `load_camera:=false load_gripper:=true` |
