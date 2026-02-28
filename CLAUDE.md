# Franka Panda + Azure Kinect Workspace

## What this project is
Franka Panda robot + Azure Kinect camera, ROS2 Humble.
Goal: hand-eye calibration, then pick-and-place using a friend's FR3 codebase adapted for Panda.

---

## How to run (every session)

**Terminal 1 — perception pipeline (Kinect + image converter + ArUco board detection):**
```bash
source /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws/install/setup.bash
ros2 launch perception_launch perception_pipeline.launch.py
```

**Terminal 2 — MoveIt + RViz (with HandEyeCalibration panel):**
```bash
ros2 launch franka_moveit_config moveit_real_arm_platform.launch.py robot_ip:=192.168.1.162 load_camera:=false load_gripper:=true
```

**Optional — view ArUco debug feed:**
```bash
ros2 run rqt_image_view rqt_image_view /aruco_tracker/debug
```

**Kill stuck Kinect:**
```bash
pkill -f azure_kinect_node && sleep 2
```

**Rebuild after changes to perception_launch:**
```bash
source /home/wah-hoo-wa/franka_ws/install/setup.bash
cd /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws
colcon build --packages-select perception_launch
```

---

## The big fix: why calibration was failing and how we fixed it

### Root cause
aruco_opencv was tracking **individual ArUco marker ID 0** (one corner of the 3×4 board).
At 1m+ distance with a 51mm marker, single-marker pose estimation has a well-known
**pose ambiguity** — two valid 3D poses exist (~180° rotation difference). aruco would
randomly pick one, causing inconsistent `object_wrt_sensor` measurements across samples.
Result: reprojection error stuck at ~0.9–1.1m no matter how many samples were taken.

### The fix: board detection mode
Configure aruco_opencv to detect the **whole 3×4 board** (all 12 markers together).
Using multiple markers eliminates the ambiguity and gives a single stable pose.

**What was created/changed:**
1. `perception_launch/config/board_descriptions.yaml` — board spec for aruco
2. `perception_pipeline.launch.py` — added `board_descriptions_path` param to aruco node
3. `perception_pipeline.launch.py` — also added image rectification in bgra_to_bgr_node.py

**Result:** reprojection error dropped from ~0.94m → **0.08m, 0.07 rad** ✓

---

## Calibration setup
- **Type:** eye-to-hand (camera fixed on tripod, ArUco board taped to robot end-effector)
- **Tool:** moveit2_calibration — HandEyeCalibration panel in RViz
- **Frames to set in panel:**
  | Field | Value |
  |-------|-------|
  | Sensor frame | `rgb_camera_link` |
  | Object frame | `board_calibboard` |
  | End-effector frame | `panda_hand` |
  | Robot base frame | `panda_link0` |
- **ArUco board:** 5X5_250 dict, 51mm markers, 3×4 grid, IDs 0–11, 5mm separation
- **Target reprojection error:** < 0.05m and < 0.05 rad

### Calibration procedure
1. Launch both terminals
2. Attach ArUco board firmly to gripper
3. In RViz HandEyeCalibration panel → set all 4 frames above
4. Move robot to a pose where board is visible (check debug feed)
5. Click **Take Sample** — only when `board_calibboard` TF is live
6. Repeat 15–20 times with **varied wrist orientations** (not just arm translations)
7. Click **Solve** → check reprojection error
8. Click **Save** → update `kinect_calib.launch.py` with new values

### Last calibration result (2026-02-26) ✓ BEST YET
```
Translation: x=0.67871, y=-1.21976, z=0.515576
Quaternion:  qx=-0.7558, qy=-0.0247, qz=0.0231, qw=0.6539
Reprojection error: 0.0450m, 0.0419 rad  (both under 0.05 target)
```
File to update: `nicholasPercep/franka_kinect_ws/src/perception/perception_launch/launch/kinect_calib.launch.py`

---

## Key files
| File | Purpose |
|------|---------|
| `perception_launch/launch/perception_pipeline.launch.py` | Single launcher: Kinect + bgra_to_bgr + aruco |
| `perception_launch/scripts/bgra_to_bgr_node.py` | Converts BGRA→BGR + rectifies, correct QoS |
| `perception_launch/config/board_descriptions.yaml` | ArUco board spec for board detection mode |
| `perception_launch/launch/kinect_calib.launch.py` | Static TF: panda_link0 → rgb_camera_link |
| `nicholasPercep/translationsFirst.yaml` | Old bad calibration data (archive) |

---

## Things that do NOT work (don't retry)
- `image_proc` QoS overrides: image_transport ignores node-level QoS params
- `image_transport republish` in launch file: crashes with exit code -11 (segfault)
- `image_is_rectified: False` with single marker: aruco pose too noisy at 1m+
- Single marker (`aruco_marker_0`) for calibration: pose ambiguity kills the solver
- `moveit_real_arm_platform.launch.py` without `load_camera:=false`: crashes (FLIR missing)

---

## Next steps
1. Do a clean calibration run (15-20 samples, varied wrist orientations)
2. Save result to `kinect_calib.launch.py`
3. Adapt friend's FR3 pick-and-place code for Panda (frame names, gripper namespace)
