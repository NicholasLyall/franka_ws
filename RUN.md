# Run Commands

## Terminal 1 — Perception (Kinect + ArUco)
```bash
export ROS_DOMAIN_ID=7
source /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws/install/setup.bash
ros2 launch perception_launch perception_pipeline.launch.py
```

## Terminal 2 — MoveIt + RViz
```bash
export ROS_DOMAIN_ID=7
source /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws/install/setup.bash
ros2 launch franka_moveit_config moveit_real_arm_platform.launch.py robot_ip:=192.168.1.162 load_camera:=false load_gripper:=true
```

## Terminal 3 — ArUco debug image viewer
```bash
export ROS_DOMAIN_ID=7
source /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view /aruco_tracker/debug
```

## If Kinect is stuck (USB error 0x00000063)
```bash
pkill -f azure_kinect_node && sleep 2
# If still stuck: sudo reboot
```

## Rebuild perception_launch after source changes
```bash
source /home/wah-hoo-wa/franka_ws/install/setup.bash
cd /home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws
colcon build --packages-select perception_launch
```
