# Task: Create robot skills directory and ROS2 packages

Your task is to create the `robot_skills` directory and then add two packages called `robot_skills_interfaces` and `robot_skills_servers`. The robot skills directory will make up the Robot manager. You will add the `pick_cube_robot_skill_server` but not the full `robot_skills_server`. These packages should be in python. Note that the robot skill actions will always call a related mtc executor action.

## References
- [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py) - Example perception pipeline to mimic for `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp](/src/crl_paper_1/mtc_executors/mtc_executor_servers/src/mtc_pick_cube_server.cpp) - The mtc server that will respond to the pick cube action call made by `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/mtc_executors/pick_cube_example.md](/src/crl_paper_1/mtc_executors/pick_cube_example.md)
- [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) - The mtc action to call within `pick_cube_robot_skill_server`.
- [/src/crl_paper_1/perception/pipeline_action_implementations/README.md](/src/crl_paper_1/perception/pipeline_action_implementations/README.md)
- [/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action) - The action to base `PickCubeRobotSkill.action` off of.
- [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml) - The default parameters to mimic.

## Context

The robot skills directory will have all the packages related to the robot manager. You will not be fully implementing the robot manager. The end goal is to have a `robot_skills_server` that will be the server for all the robot skill pipelines. Currently, only the pick cube pipeline is ready. So you will be making a `pick_cube_robot_skill_server` that only servers the `PickCubeRobotSkill` action. Each robot skill pipeline will consist of a perception pipeline followed by a call to a specific mtc executor action. The directory and packages should be designed keeping in mind that there will be more robot skills added.

## Description

Within the `src/crl_paper_1/robot_skills` directory the structure of the `robot_skills_interfaces` and `robot_skills_servers` packages should be similar to `src/crl_paper_1/perception/pipeline_action_msgs` and `src/crl_paper_1/perception/pipeline_action_implementations` respectivly. The `PickCubeRobotSkill.action` should be based off of [/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action). The `pick_cube_robot_skill_server.py` should be based off of [/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py) but it should end by calling the [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) action instead of publishing the cube object. The defalt parameters should be similar to [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml).

Note that `pipeline_action_msgs` and `pipeline_action_implementations` are perception demos and should not be used or depended on by anything in `robot_skills`. They are just meant as examples and their pipelines should be copied. The MTC executer actions will control the actual robot and be called by the robot skills. The robot skills are essentially wrapers around the full perception, planning, and control pipeline.

## TODO:
1) create a directory called `src/crl_paper_1/robot_skills`.
2) create a ros2 package called `robot_skills_interfaces`. 
3) create a ros2 action called `PickCubeRobotSkill.action` based on [FindCube.action](/src/crl_paper_1/perception/pipeline_action_msgs/action/FindCube.action)
4) create a ros2 package called `robot_skills_servers`.
5) create a ros2 action server called `pick_cube_robot_skill_server` based on [find_cube_server_adjustable.py](/src/crl_paper_1/perception/pipeline_action_implementations/pipeline_action_implementations/find_cube_server_adjustable.py), which calls the [PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action) action.
6) add a config file for `pick_cube_robot_skill_server` similar to [/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml](/src/crl_paper_1/perception/pipeline_action_implementations/config/find_cube_adjustable_params.yaml). Keep the parameters for adjustment parameters.
7) add documentation for `pick_cube_robot_skill_server` similar to [/src/crl_paper_1/perception/pipeline_action_implementations/README.md](/src/crl_paper_1/perception/pipeline_action_implementations/README.md)

## Pick Cube Robot Skill Pipeline

* receive action call with text prompt and cube size.
* get point cloud using obj_seg_client class.
* apply point cloud transform if enabled.
* Use augmented point cloud as input to cube perception pipeline.
* receive cube pose.
* transform to world frame.
* optional projection to xy-plane: remove roll/pitch and nothing else.
* apply transform to cube if enabled.
* translate into mtc pick cube action call.
* run mtc pick cube action.
* return result of full pick cube robot skill action.