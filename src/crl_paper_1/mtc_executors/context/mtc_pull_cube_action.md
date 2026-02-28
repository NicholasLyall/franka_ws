# MTC Pull Cube

We need to add a new MTC executor for the open drawer task. I think we can simplify this down to a pull cube MTC executor. Similar to the pick cube MTC executor we will receive a pose representing the detected grasp for the drawer handle. We can assume the perception pipeline will be able to determine the correct grasp pose. 

## Action description: 

We are given a grasp pose as a cube. Assume that the cube pose will probably have its z-axis in the xy-plane of the world frame and its y-axis parallel to the z-axis of the world frame though this is not guaranteed. Similar to `mtc_pick_cube_server.cpp` we will move to the approach position then approach along the z-axis of the cube which should be 180 degrees rotation form the z-axis of hand frame (`fr3_hand_tcp` by default) with the grippers y-axis parallel to the cubes y-axis. Essentially we come at the handle from the normal direction (perpendicular to plane) and oriented to fit the fingers through the handle. Then we execute the grasp. Here is where we have the main difference from pick cube. We now pull relative to the hand frames \-Z axis a distance d which is provided in the action request using move relative. Then we open the gripper. If the cube was attached in the planning scene then it should now be detached. From this point the script will better match the end of place cube. We will again use a move relative to move the gripper along the hand frames \-Z axis a hard coded distance matching that of the lift operation in pick or place cube. Then we will return to the “ready” position. 

## Action definition: 

* Goal  
  * cube\_pose (pose of the hand with z-axis away from the drawer, y-axis towards the handle opening, and x-axis towards the long side of the handle).  
  * cube\_size (this is the length of the small side of the handle. We can approximate it as cube\_size since we will pinch the sides of the handle).  
  * pull\_distance (distance to pull the cube or drawer).  
* Result  
  * bool success  
  * string error\_message  
* Feedback  
  * string status

## What to add or edit:

* `mtc_executor_interfaces` package  
  * add `MTCPullCube.action`  
  * edit `CMakeLists.txt`  
* `mtc_executor_servers` package  
  * Add `mtc_pull_cube_server.cpp`  
  * Add `mtc_pull_cube_server.launch.py`  
  * Edit  `CMakeLists.txt`  
  *    
* Add `src/crl_paper_1/mtc_executors/mtc_pull_cube_example.md`  
  * (similar to `src/crl_paper_1/mtc_executors/place_cube_example.md`)

## References:

* \[/src/crl\_paper\_1/mtc\_executors/place\_cube\_example.md\](/src/crl\_paper\_1/mtc\_executors/place\_cube\_example.md)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/src/mtc\_place\_cube\_server.cpp\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/src/mtc\_place\_cube\_server.cpp)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/launch/mtc\_place\_cube\_server.launch.py\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/launch/mtc\_place\_cube\_server.launch.py)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_interfaces/action/MTCPlaceCube.action\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_interfaces/action/MTCPlaceCube.action)  
* \[/src/crl\_paper\_1/mtc\_executors/pick\_cube\_example.md\](/src/crl\_paper\_1/mtc\_executors/pick\_cube\_example.md)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/src/mtc\_pick\_cube\_server.cpp\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/src/mtc\_pick\_cube\_server.cpp)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/launch/mtc\_pick\_cube\_server.launch.py\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/launch/mtc\_pick\_cube\_server.launch.py)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_interfaces/action/PickCube.action\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_interfaces/action/PickCube.action)  
* \[/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/include/mtc\_executor\_servers/static\_scene\_setup.hpp\](/src/crl\_paper\_1/mtc\_executors/mtc\_executor\_servers/include/mtc\_executor\_servers/static\_scene\_setup.hpp)
