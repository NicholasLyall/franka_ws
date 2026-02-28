# Task: Add Stack Cube Robot Skill to the Robot Skills API

Update the packages and tests in `src/crl_paper_1/robot_skills_api` to include the new stack `StackCubeRobotSkill` action. 

## Description:

1) Within `src/crl_paper_1/robot_skills_api` there are two packages `robot_skills_api_client` and `robot_skills_api_server`. These packages must be updated to include a new robot skill action called `StackCubeRobotSkill`. You should miror the existing action integrations and make minimal changes as needed to integrate the new aciton. 

2) When you are done add a test file to the `src/crl_paper_1/robot_skills_api/test` directory similar to the existing ones.

3) Finally, update the documentation in `robot_skills_api_client` to include a list of API functions and usage.

### API HTTP endpoint

The new route name should be `/stack_cube_robot_skill` (mirroring action name). Use payload: `prompt`, `base_cube_size`, and `picked_cube_size`. Use response shape `{"success": bool, "message": str}` like `pick_cube_robot_skill`.

## References:

- [/src/crl_paper_1/robot_skills_api/robot_skills_api_client/robot_skills_api_client/robot_skills_api_client.py](/src/crl_paper_1/robot_skills_api/robot_skills_api_client/robot_skills_api_client/robot_skills_api_client.py)
- [/src/crl_paper_1/robot_skills_api/robot_skills_api_server/robot_skills_api_server/robot_skills_api_server.py](/src/crl_paper_1/robot_skills_api/robot_skills_api_server/robot_skills_api_server/robot_skills_api_server.py)
- [/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/StackCubeRobotSkill.action](/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/StackCubeRobotSkill.action)