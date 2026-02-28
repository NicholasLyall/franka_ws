# Task Background

I currently have a working pick and place demo. It uses a perception package to find an object and create a cylinder around it. Then a moveit task constructor (mtc) pipeline uses the cylinder to pick up the object and place it. 

I want to create a new test directory for different mtc pipelines. These pipelines will be completely separated from perception. I want each one to be wrapped in a ROS2 action interface. Thus I could launch the mtc action server and then call the action and pass needed info like cylinder pose and size. The action server will then run the mtc pipeline to pick the object and place it. This is just an example since I will be doing new mtc pipelines. 

To help get started I want to adapt the existing pick and place demo into this sort of action architecture to serve as an example implementation before starting new mtc pipelines for different objects and scenarios. 

# Info on Existing Demo Code

I have some existing demo code that can be adapted as an example of our new action implementations. There are two demo packages: franka\_pick\_place\_demo\_object\_detection and franka\_pick\_place\_demo.

franka\_pick\_place\_demo has example code with hard coded object positions. The [readme.md](/src/franka_pick_place_demo/readme.md) explains how to run the demo. The mtc pipeline is implemented in [mtc\_node.cpp](/src/franka_pick_place_demo/src/mtc_node.cpp) and the launch is in [pick\_place\_node.launch.py](/src/franka_pick_place_demo/launch/pick_place_node.launch.py). There is also a moveit launch file that is called [moveit.launch.py](/src/franka_pick_place_demo/launch/moveit.launch.py) and is needed for the demo to work.

franka\_pick\_place\_demo\_object\_detection has example code for pick and place with perception being used to do object detection. A service is used to get the object pose. That pose is then added as a cylinder object in the planning scene to be grasped. An mtc pipeline is used for picking up the target cylinder and placing it. The [readme.md](/src/franka_pick_place_demo_object_detection/README.md) explains how to run the demo. The mtc pipeline is implemented in [mtc\_node.cpp](/src/franka_pick_place_demo_object_detection/src/mtc_node.cpp) and the launch is in [pick\_place\_node.launch.py](/src/franka_pick_place_demo_object_detection/launch/pick_place_node.launch.py). It requires the same moveit launch file used in franka\_pick\_place\_demo [moveit.launch.py](/src/franka_pick_place_demo/launch/moveit.launch.py).

# Task

You are helping to adapt an existing pick and place demo into an example action interface implementation. I have made a new directory for this project and added a [readme.md](/src/robot_skills_mtc_actions/readme.md). Your task is to create two new ros2 packages in the project directory:

1) First, create a ROS 2 interface package that defines custom action interfaces. It contains only .action definition files and no executable nodes. It exists to generate and share action message types across multiple implementation packages. In it define the example action interface needed to translate the existing mtc pick and place into an action.  
2) Second, one package will be for the mtc action implementations. These are the nodes that will run the mtc pipelines. Adapt the existing pick and place demo into one where the object info is passed in the action call. Thus it will just be in charge of running the mtc pipeline to move the given object.

Additionally, this package should not need to depend on other custom packages. You are not implementing any perception. Your task is constrained to implementing the mtc action server. You may need to copy the moveit launch into your new mtc skill implementation package. Then write a pick\_place\_example.md file that explains how to use the new action interface. 

The example you are making will mirror the demo code I provided. The key difference is that instead of using a perception package or hardcoded value to get the cylinder info, it will use an action interface. It will receive a pose and optionally a size through an action call. If not implementing size then use a hard coded size. The pose and size info is used to add a target cylinder to the planning scene. Then the mtc code will attempt to pick and place the target object as done in the example code. You are basically wrapping the demo in an action interface and removing the dependency on perception.

Make sure that the planning scene is handled in a way where the action can be called again. As in, the target cylinder should be removed before adding a new one. I believe the demos have examples on how to do this.

I will test by following your launch instruction and then sending an action command with a test pose for the cylinder. I expect it to function mostly the same as the demo code would if the pose came from the perception service.