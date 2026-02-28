"""Test StackCubeRobotSkill action via API."""

import sys
from pathlib import Path

# Allow running without installation
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_skills_api_client"))

from robot_skills_api_client import RobotSkillsAPIClient


def main():
    client = RobotSkillsAPIClient("http://localhost:5001")

    # Health check
    if not client.health_check():
        print("ERROR: Server not reachable")
        return

    print("Calling stack_cube_robot_skill...")
    success, message = client.stack_cube_robot_skill(
        prompt="blue cube",
        base_cube_size=0.04,
        picked_cube_size=0.04,
    )

    print(f"Result: success={success}, message={message}")


if __name__ == "__main__":
    main()
