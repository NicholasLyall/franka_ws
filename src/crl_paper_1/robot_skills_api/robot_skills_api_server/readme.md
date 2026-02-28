# Robot Skills API Server

## Build
```bash
colcon build --packages-select robot_skills_api_server   --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Launch
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch  robot_skills_api_server robot_skills_api_server.launch.py
```