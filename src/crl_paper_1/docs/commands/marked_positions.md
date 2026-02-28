```bash
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube "{
  target_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.63, y: 0.23, z: 0.05},
      orientation: {x: 0.0, y: 0.0, z: 0.29552, w: 0.95534}
    }
  },
  side_length: 0.04
}"
```
```bash
ros2 action send_goal /mtc_place_cube mtc_executor_interfaces/action/MTCPlaceCube "{
  cube_place_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.63, y: 0.23, z: 0.05},
      orientation: {x: 0.0, y: 0.0, z: 0.29552, w: 0.95534}
    }
  },
  side_length: 0.04
}"
```
```bash
ros2 action send_goal /mtc_pick_cube mtc_executor_interfaces/action/PickCube "{
  target_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.60, y: -0.29, z: 0.05},
      orientation: {x: 0.0, y: 0.0, z: 0.29552, w: 0.95534}
    }
  },
  side_length: 0.04
}"
```
```bash
ros2 action send_goal /mtc_place_cube mtc_executor_interfaces/action/MTCPlaceCube "{
  cube_place_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.60, y: -0.29, z: 0.05},
      orientation: {x: 0.0, y: 0.0, z: 0.29552, w: 0.95534}
    }
  },
  side_length: 0.04
}"
```
```bash
ros2 action send_goal /mtc_pull_cube mtc_executor_interfaces/action/MTCPullCube "{
  cube_pose: {
    header: {frame_id: 'world'},
    pose: {
      position: {x: 0.572811, y: -0.386542, z: 0.176989},
      orientation: {x: -0.707, y: 0.0, z: 0.0, w: 0.707}
    }
  },
  cube_size: 0.025,
  min_pull_distance: 0.10,
  max_pull_distance: 0.20
}"
```