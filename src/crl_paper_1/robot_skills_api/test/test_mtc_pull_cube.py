"""Test MTCPullCube action via API."""

import sys
from pathlib import Path

# Allow running without installation
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_skills_api_client"))

from robot_skills_api_client import RobotSkillsAPIClient


def main():
    client = RobotSkillsAPIClient("http://localhost:5001")

    if not client.health_check():
        print("ERROR: Server not reachable")
        return

    print("Calling mtc_pull_cube...")
    success, error_message = client.mtc_pull_cube(
        frame_id="world",
        position_x=0.572811,
        position_y=-0.386542,
        position_z=0.176989,
        orientation_x=-0.707,
        orientation_y=0.0,
        orientation_z=0.0,
        orientation_w=0.707,
        cube_size=0.025,
        min_pull_distance=0.10,
        max_pull_distance=0.20,
    )

    print(f"Result: success={success}, error_message={error_message}")


if __name__ == "__main__":
    main()
