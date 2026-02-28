# main_launch_files

Two things to run. Always start robot first.

---

## 1. robot.launch.py

```bash
source /home/wah-hoo-wa/franka_ws/install/setup.bash
ros2 launch main_launch_files robot.launch.py robot_ip:=192.168.1.162
```

**Launches:**
- MoveIt + move_group + RViz
- robot_state_publisher, ros2_control, joint controllers
- Panda gripper action server
- Azure Kinect driver
- MTC pick cube action server (`/mtc_pick_cube`)
- rqt_image_view window showing `/k4a/rgb/image_raw`

**TFs published:**
- `panda_link0 → world` (identity)
- `panda_link0 → camera_base` (hand-eye calibration 2026-02-27)
- `panda_link0 → base` (identity alias)
- Full robot joint TF tree

**Key topics:**
- `/k4a/rgb/image_raw` — raw BGRA from Kinect
- `/k4a/depth_to_rgb/image_raw` — depth aligned to RGB (float32)

---

## 2. scripts/cube_coordinator.py

Run after robot.launch.py. Starts the Flask segmentation server automatically.

```bash
source /home/wah-hoo-wa/franka_ws/install/setup.bash
python3 /home/wah-hoo-wa/franka_ws/src/main_launch_files/scripts/cube_coordinator.py
```

**What it does:**
- Starts Flask (GroundingDINO + SAM2) and waits until models are loaded
- Drops into a CLI prompt

**Commands:**
```
find cube          → asks for color, detects cube, prints world-frame position, publishes /cube_marker
find and pick cube → same as above, then sends pick goal to robot
quit
```

**Topics published:**
- `/cube_marker` — detected cube pose in `world` frame
