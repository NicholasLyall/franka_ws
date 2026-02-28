"""Test MTCPlaceCube action via API."""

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

    print("Calling mtc_place_cube...")
    success, error_message = client.mtc_place_cube(
        frame_id="world",
        position_x=0.63,
        position_y=0.23,
        position_z=0.05,
        orientation_x=0.0,
        orientation_y=0.0,
        orientation_z=0.29552,
        orientation_w=0.95534,
        side_length=0.04
    )

    print(f"Result: success={success}, error_message={error_message}")


if __name__ == "__main__":
    main()
