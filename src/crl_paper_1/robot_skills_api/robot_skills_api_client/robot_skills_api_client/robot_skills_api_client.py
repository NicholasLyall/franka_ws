"""Pure Python client for robot skills API - no ROS2 dependencies."""

import requests
import json
from typing import Tuple, Dict, Any, Optional


class RobotSkillsAPIClient:
    """
    Client for calling robot skill and MTC executor actions over HTTP.

    No ROS2 dependencies - works in any Python environment.
    """

    def __init__(self, server_url: str = "http://localhost:5001", timeout: float = 120.0):
        """
        Args:
            server_url: Base URL of robot_skills_api_server
            timeout: Request timeout in seconds (default 120s for long operations)
        """
        self.server_url = server_url.rstrip('/')
        self.timeout = timeout

    def health_check(self) -> bool:
        """Check if server is reachable and ready."""
        try:
            response = requests.get(f"{self.server_url}/health", timeout=5.0)
            return response.status_code == 200
        except Exception:
            return False

    def pick_cube_robot_skill(
        self,
        prompt: str,
        cube_size: float
    ) -> Tuple[bool, str]:
        """
        Execute high-level pick cube robot skill (perception + MTC).

        Args:
            prompt: Natural language description (e.g., "small red cube")
            cube_size: Expected cube side length in meters

        Returns:
            (success, message)
        """
        payload = {
            "prompt": prompt,
            "cube_size": cube_size
        }
        return self._call_action("pick_cube_robot_skill", payload)

    def stack_cube_robot_skill(
        self,
        prompt: str,
        base_cube_size: float,
        picked_cube_size: float
    ) -> Tuple[bool, str]:
        """
        Execute high-level stack cube robot skill (perception + MTC).

        Args:
            prompt: Natural language description of base cube (e.g., "blue cube")
            base_cube_size: Base cube side length in meters
            picked_cube_size: Held cube side length in meters

        Returns:
            (success, message)
        """
        payload = {
            "prompt": prompt,
            "base_cube_size": base_cube_size,
            "picked_cube_size": picked_cube_size,
        }
        return self._call_action("stack_cube_robot_skill", payload)

    def mtc_place_cube(
        self,
        frame_id: str,
        position_x: float,
        position_y: float,
        position_z: float,
        orientation_x: float,
        orientation_y: float,
        orientation_z: float,
        orientation_w: float,
        side_length: float
    ) -> Tuple[bool, str]:
        """
        Execute MTC place cube action (low-level motion primitive).

        Args:
            frame_id: Reference frame (typically "world")
            position_x, position_y, position_z: Target position in meters
            orientation_x, orientation_y, orientation_z, orientation_w: Target quaternion
            side_length: Cube side length in meters

        Returns:
            (success, error_message)
        """
        payload = {
            "cube_place_pose": {
                "header": {"frame_id": frame_id},
                "pose": {
                    "position": {"x": position_x, "y": position_y, "z": position_z},
                    "orientation": {"x": orientation_x, "y": orientation_y,
                                   "z": orientation_z, "w": orientation_w}
                }
            },
            "side_length": side_length
        }
        return self._call_action("mtc_place_cube", payload)

    def mtc_pick_cube(
        self,
        frame_id: str,
        position_x: float,
        position_y: float,
        position_z: float,
        orientation_x: float,
        orientation_y: float,
        orientation_z: float,
        orientation_w: float,
        side_length: float
    ) -> Tuple[bool, str]:
        """
        Execute MTC pick cube action (low-level motion primitive).

        Args:
            frame_id: Reference frame (typically "world")
            position_x, position_y, position_z: Target position in meters
            orientation_x, orientation_y, orientation_z, orientation_w: Target quaternion
            side_length: Cube side length in meters

        Returns:
            (success, error_message)
        """
        payload = {
            "target_pose": {
                "header": {"frame_id": frame_id},
                "pose": {
                    "position": {"x": position_x, "y": position_y, "z": position_z},
                    "orientation": {"x": orientation_x, "y": orientation_y,
                                   "z": orientation_z, "w": orientation_w}
                }
            },
            "side_length": side_length
        }
        return self._call_action("mtc_pick_cube", payload)

    def mtc_pull_cube(
        self,
        frame_id: str,
        position_x: float,
        position_y: float,
        position_z: float,
        orientation_x: float,
        orientation_y: float,
        orientation_z: float,
        orientation_w: float,
        cube_size: float,
        min_pull_distance: float,
        max_pull_distance: float
    ) -> Tuple[bool, str]:
        """
        Execute MTC pull cube action (low-level motion primitive).

        Args:
            frame_id: Reference frame (typically "world")
            position_x, position_y, position_z: Cube pose position in meters
            orientation_x, orientation_y, orientation_z, orientation_w: Cube pose quaternion
            cube_size: Cube side length in meters
            min_pull_distance: Minimum pull distance in meters
            max_pull_distance: Maximum pull distance in meters

        Returns:
            (success, error_message)
        """
        payload = {
            "cube_pose": {
                "header": {"frame_id": frame_id},
                "pose": {
                    "position": {"x": position_x, "y": position_y, "z": position_z},
                    "orientation": {"x": orientation_x, "y": orientation_y,
                                   "z": orientation_z, "w": orientation_w}
                }
            },
            "cube_size": cube_size,
            "min_pull_distance": min_pull_distance,
            "max_pull_distance": max_pull_distance,
        }
        return self._call_action("mtc_pull_cube", payload)

    def _call_action(self, action_name: str, payload: Dict[str, Any]) -> Tuple[bool, str]:
        """
        Internal method to call an action endpoint.

        Args:
            action_name: Action endpoint name
            payload: Request payload (goal fields)

        Returns:
            (success, message/error_message)
        """
        try:
            response = requests.post(
                f"{self.server_url}/{action_name}",
                json=payload,
                timeout=self.timeout
            )

            if response.status_code != 200:
                return False, f"HTTP error {response.status_code}: {response.text}"

            result = response.json()
            success = result.get("success", False)
            message = result.get("message") or result.get("error_message", "Unknown error")

            return success, message

        except requests.exceptions.Timeout:
            return False, f"Request timeout after {self.timeout}s"
        except requests.exceptions.ConnectionError:
            return False, f"Connection failed to {self.server_url}"
        except Exception as e:
            return False, f"Client error: {str(e)}"
