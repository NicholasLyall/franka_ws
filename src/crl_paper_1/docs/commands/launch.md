# Launch Robot Skill Server

## Build Full:
```bash
colcon build \
  --packages-select \
    mtc_executor_interfaces \
    mtc_executor_servers \
    obj_seg_client \
    perception_pipelines \
    robot_skills_interfaces \
    robot_skills_servers \
    robot_skills_api_server \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```


## Launch Full:

**Terminal 1:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

export FRANKA_IP=192.168.1.11
echo "FRANKA_IP set to $FRANKA_IP"

ros2 launch mtc_executor_servers moveit.launch.py  robot_ip:=$FRANKA_IP load_gripper:=true use_fake_hardware:=false fake_sensor_commands:=false
```

**Terminal 2:** 
```bash
source /opt/ros/humble/setup.bash

ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 1 world base
```

**Terminal 3:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch perception_launch azure_kinect_driver.launch.py
```

**Terminal 4:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch perception_launch kinect_calib.launch.py
```

**Terminal 5:** 
```bash
cd ~/franka_kinect_ws/src/crl_paper_1/perception/obj_seg_server
source ~/franka_kinect_ws/.venv/bin/activate

python obj_seg_server.py --config config/lab.yaml
```

**Terminal 6:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py
```

**Terminal 7:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py
```

**Terminal 8:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py   params_file:=~/franka_kinect_ws/src/crl_paper_1/robot_skills/robot_skills_servers/config/pick_cube_calib_compensation.yaml
```

**Terminal 9:** 
```bash
source /opt/ros/humble/setup.bash
cd ~/franka_kinect_ws
source install/setup.bash

ros2 launch  robot_skills_api_server robot_skills_api_server.launch.py
```