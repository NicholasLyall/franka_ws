# Task: Add Pull Cube MTC Executor to the Robot Skills API

Update the packages and tests in `src/crl_paper_1/robot_skills_api` to include the new stack `MTCPullCube` action. 

## Description:

1) Within `src/crl_paper_1/robot_skills_api` there are two packages `robot_skills_api_client` and `robot_skills_api_server`. These packages must be updated to include a new mtc executor action called `MTCPullCube`. You should miror the existing action integrations and make minimal changes as needed to integrate the new aciton. 

2) When you are done add a test file to the `src/crl_paper_1/robot_skills_api/test` directory similar to the existing ones.

3) Finally, update the documentation in `robot_skills_api_client`.

### API HTTP endpoint

The new route name should be `/mtc_pull_cube` (mirroring action name). Use payload: `cube_pose`, `cube_size`, `min_pull_distance`, and `max_pull_distance`. Use response shape `{"success": bool, "message": str}` like `mtc_place_cube`.

## References:

- [/src/crl_paper_1/robot_skills_api/robot_skills_api_client/robot_skills_api_client/robot_skills_api_client.py](/src/crl_paper_1/robot_skills_api/robot_skills_api_client/robot_skills_api_client/robot_skills_api_client.py)
- [/src/crl_paper_1/robot_skills_api/robot_skills_api_server/robot_skills_api_server/robot_skills_api_server.py](/src/crl_paper_1/robot_skills_api/robot_skills_api_server/robot_skills_api_server/robot_skills_api_server.py)
- [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPullCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPullCube.action)