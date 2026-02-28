# Task: Create Robot Skills API Network Wrapper

Create a network-based API to expose robot skill and MTC executor actions to non-ROS2 Python programs. This follows the same proven pattern as `obj_seg_server/obj_seg_client`.

## Overview

**Purpose:** Allow lab members to control the robot from pure Python scripts without installing ROS2.

**Architecture:**
```
User Python Script (no ROS2 required)
    ↓
robot_skills_api_client.py (Pure Python, HTTP requests)
    ↓ network (HTTP/JSON)
robot_skills_api_server.py (Flask + ROS2 action clients)
    ↓ ROS2 actions
Action servers (robot_skills_servers, mtc_executor_servers)
```

## Package Structure

Create directory structure:
```
robot_skills_api/
├── robot_skills_api_server/
│   ├── setup.py
│   ├── package.xml
│   ├── robot_skills_api_server/
│   │   ├── __init__.py
│   │   └── robot_skills_api_server.py
│   ├── config/
│   │   └── server_config.yaml
│   └── launch/
│       └── robot_skills_api_server.launch.py
├── robot_skills_api_client/
│   ├── setup.py
│   ├── setup.cfg
│   ├── package.xml  # For colcon discoverability only
│   ├── robot_skills_api_client/
│   │   ├── __init__.py
│   │   └── robot_skills_api_client.py
│   └── README.md
└── test/
    ├── test_pick_cube_robot_skill.py
    ├── test_mtc_place_cube.py
    └── test_mtc_pick_cube.py
```

## Actions to Expose

The API exposes **3 action interfaces:**

1. **PickCubeRobotSkill** (robot skill - high level)
   - [/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/PickCubeRobotSkill.action](/src/crl_paper_1/robot_skills/robot_skills_interfaces/action/PickCubeRobotSkill.action)
   
2. **MTCPlaceCube** (MTC executor - low level)
   - [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPlaceCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/MTCPlaceCube.action)
   
3. **PickCube** (MTC executor - low level, should be MTCPickCube but not renamed yet)
   - [/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action](/src/crl_paper_1/mtc_executors/mtc_executor_interfaces/action/PickCube.action)

## Package 1: robot_skills_api_client (Pure Python)

**CRITICAL: NO ROS2 DEPENDENCIES.** This must be importable in environments without ROS2.

### package.xml

Colcon-discoverable like `obj_seg_client`, but no ROS2 imports in Python code.

### robot_skills_api_client.py

```python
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
```

## Package 2: robot_skills_api_server (ROS2 + Flask)

### Dependencies

- Flask
- rclpy, rclpy_action
- robot_skills_interfaces (for PickCubeRobotSkill action)
- mtc_executor_interfaces (for MTCPlaceCube and PickCube actions)
- geometry_msgs

### robot_skills_api_server.py

```python
"""Flask server exposing robot skill and MTC executor actions via HTTP."""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from flask import Flask, request, jsonify
import threading
import time
from typing import Dict, Any, Tuple

from robot_skills_interfaces.action import PickCubeRobotSkill
from mtc_executor_interfaces.action import MTCPlaceCube, PickCube
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import Header


class RobotSkillsAPIServer(Node):
    """ROS2 node that provides Flask HTTP API for robot actions."""
    
    def __init__(self):
        super().__init__('robot_skills_api_server')
        
        # Declare parameters
        self.declare_parameter('port', 5001)
        self.declare_parameter('host', '0.0.0.0')
        
        # Action clients
        self.pick_cube_skill_client = ActionClient(
            self, PickCubeRobotSkill, '/pick_cube_robot_skill'
        )
        self.mtc_place_cube_client = ActionClient(
            self, MTCPlaceCube, '/mtc_place_cube'
        )
        self.mtc_pick_cube_client = ActionClient(
            self, PickCube, '/mtc_pick_cube'
        )
        
        self.get_logger().info("Waiting for action servers...")
        
        # Wait for action servers with timeout
        timeout_sec = 30.0
        if not self.pick_cube_skill_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("PickCubeRobotSkill action server not available")
        if not self.mtc_place_cube_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("MTCPlaceCube action server not available")
        if not self.mtc_pick_cube_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("PickCube action server not available")
        
        self.get_logger().info("RobotSkillsAPIServer initialized")
    
    def pick_cube_robot_skill(self, prompt: str, cube_size: float) -> Tuple[bool, str]:
        """Execute PickCubeRobotSkill action."""
        goal = PickCubeRobotSkill.Goal()
        goal.prompt = prompt
        goal.cube_size = cube_size
        
        return self._execute_action(self.pick_cube_skill_client, goal, "PickCubeRobotSkill")
    
    def mtc_place_cube(self, payload: Dict[str, Any]) -> Tuple[bool, str]:
        """Execute MTCPlaceCube action."""
        goal = MTCPlaceCube.Goal()
        
        # Parse cube_place_pose
        pose_data = payload["cube_place_pose"]
        goal.cube_place_pose = PoseStamped()
        goal.cube_place_pose.header = Header()
        goal.cube_place_pose.header.frame_id = pose_data["header"]["frame_id"]
        
        pose = pose_data["pose"]
        goal.cube_place_pose.pose = Pose()
        goal.cube_place_pose.pose.position = Point(
            x=pose["position"]["x"],
            y=pose["position"]["y"],
            z=pose["position"]["z"]
        )
        goal.cube_place_pose.pose.orientation = Quaternion(
            x=pose["orientation"]["x"],
            y=pose["orientation"]["y"],
            z=pose["orientation"]["z"],
            w=pose["orientation"]["w"]
        )
        
        goal.side_length = payload["side_length"]
        
        return self._execute_action(self.mtc_place_cube_client, goal, "MTCPlaceCube")
    
    def mtc_pick_cube(self, payload: Dict[str, Any]) -> Tuple[bool, str]:
        """Execute PickCube (MTC) action."""
        goal = PickCube.Goal()
        
        # Parse target_pose
        pose_data = payload["target_pose"]
        goal.target_pose = PoseStamped()
        goal.target_pose.header = Header()
        goal.target_pose.header.frame_id = pose_data["header"]["frame_id"]
        
        pose = pose_data["pose"]
        goal.target_pose.pose = Pose()
        goal.target_pose.pose.position = Point(
            x=pose["position"]["x"],
            y=pose["position"]["y"],
            z=pose["position"]["z"]
        )
        goal.target_pose.pose.orientation = Quaternion(
            x=pose["orientation"]["x"],
            y=pose["orientation"]["y"],
            z=pose["orientation"]["z"],
            w=pose["orientation"]["w"]
        )
        
        goal.side_length = payload["side_length"]
        
        return self._execute_action(self.mtc_pick_cube_client, goal, "PickCube")
    
    def _execute_action(self, client, goal, action_name: str) -> Tuple[bool, str]:
        """
        Execute an action and wait for result.
        
        Args:
            client: Action client
            goal: Action goal message
            action_name: Name for logging
            
        Returns:
            (success, message/error_message)
        """
        self.get_logger().info(f"Sending {action_name} goal...")
        
        # Send goal
        send_goal_future = client.send_goal_async(goal)
        
        rclpy.spin_until_future_complete(self, send_goal_future, timeout_sec=10.0)
        
        if not send_goal_future.done():
            return False, f"{action_name}: Goal send timeout"
        
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            return False, f"{action_name}: Goal rejected by server"
        
        self.get_logger().info(f"{action_name} goal accepted, waiting for result...")
        
        # Wait for result (no timeout - some actions take a long time)
        result_future = goal_handle.get_result_async()
        
        rclpy.spin_until_future_complete(self, result_future)
        
        if not result_future.done():
            return False, f"{action_name}: Result retrieval failed"
        
        result = result_future.result().result
        
        # Extract success and message based on action type
        if hasattr(result, 'success'):
            success = result.success
            message = result.message if hasattr(result, 'message') else \
                     result.error_message if hasattr(result, 'error_message') else ""
        else:
            success = False
            message = "Unknown result format"
        
        self.get_logger().info(f"{action_name} completed: success={success}")
        
        return success, message


def create_flask_app(ros_node: RobotSkillsAPIServer) -> Flask:
    """Create Flask app with route handlers."""
    app = Flask(__name__)
    
    @app.route('/health', methods=['GET'])
    def health():
        """Health check endpoint."""
        return jsonify({"status": "ready"}), 200
    
    @app.route('/pick_cube_robot_skill', methods=['POST'])
    def pick_cube_robot_skill():
        """Execute PickCubeRobotSkill action."""
        data = request.json
        success, message = ros_node.pick_cube_robot_skill(
            prompt=data['prompt'],
            cube_size=data['cube_size']
        )
        return jsonify({"success": success, "message": message}), 200
    
    @app.route('/mtc_place_cube', methods=['POST'])
    def mtc_place_cube():
        """Execute MTCPlaceCube action."""
        data = request.json
        success, error_message = ros_node.mtc_place_cube(data)
        return jsonify({"success": success, "error_message": error_message}), 200
    
    @app.route('/mtc_pick_cube', methods=['POST'])
    def mtc_pick_cube():
        """Execute PickCube (MTC) action."""
        data = request.json
        success, error_message = ros_node.mtc_pick_cube(data)
        return jsonify({"success": success, "error_message": error_message}), 200
    
    return app


def main():
    """Run Flask server with ROS2 node in separate thread."""
    rclpy.init()
    
    ros_node = RobotSkillsAPIServer()
    
    # Get Flask parameters
    port = ros_node.get_parameter('port').value
    host = ros_node.get_parameter('host').value
    
    # Create Flask app
    app = create_flask_app(ros_node)
    
    # Run ROS2 spin in separate thread
    ros_thread = threading.Thread(target=lambda: rclpy.spin(ros_node), daemon=True)
    ros_thread.start()
    
    ros_node.get_logger().info(f"Starting Flask server on {host}:{port}")
    
    # Run Flask (blocking)
    app.run(host=host, port=port, debug=False, threaded=True)
    
    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

## Configuration and Launch

### config/server_config.yaml

```yaml
robot_skills_api_server:
  ros__parameters:
    host: "0.0.0.0"
    port: 5001
```

### launch/robot_skills_api_server.launch.py

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_skills_api_server')
    config = os.path.join(pkg_share, 'config', 'server_config.yaml')
    
    return LaunchDescription([
        Node(
            package='robot_skills_api_server',
            executable='robot_skills_api_server',
            name='robot_skills_api_server',
            output='screen',
            parameters=[config]
        )
    ])
```

## Test Scripts

Create simple test scripts in `robot_skills_api/test/`:

### test_pick_cube_robot_skill.py

```python
"""Test PickCubeRobotSkill action via API."""

from robot_skills_api_client import RobotSkillsAPIClient


def main():
    client = RobotSkillsAPIClient("http://localhost:5001")
    
    # Health check
    if not client.health_check():
        print("ERROR: Server not reachable")
        return
    
    print("Calling pick_cube_robot_skill...")
    success, message = client.pick_cube_robot_skill(
        prompt="small red cube",
        cube_size=0.04
    )
    
    print(f"Result: success={success}, message={message}")


if __name__ == "__main__":
    main()
```

### test_mtc_place_cube.py

```python
"""Test MTCPlaceCube action via API."""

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
```

### test_mtc_pick_cube.py

```python
"""Test PickCube (MTC) action via API."""

from robot_skills_api_client import RobotSkillsAPIClient


def main():
    client = RobotSkillsAPIClient("http://localhost:5001")
    
    if not client.health_check():
        print("ERROR: Server not reachable")
        return
    
    print("Calling mtc_pick_cube...")
    success, error_message = client.mtc_pick_cube(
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
```

## Usage Context

**Target users:** Lab members who want to use the robot without learning ROS2.

**Typical workflow:**
1. Lab admin launches full robot system (MoveIt, action servers, API server)
2. Lab member writes simple Python script importing `robot_skills_api_client`
3. Script calls `client.pick_cube_robot_skill()` or MTC actions directly
4. Robot executes task, returns success/failure

**Use cases:**
- **High-level robot skills** (`pick_cube_robot_skill`): Perception + planning + execution
- **Low-level MTC executors** (`mtc_pick_cube`, `mtc_place_cube`): Motion primitives only

Lab members can choose appropriate level based on their needs.

## Testing Workflow

```bash
# Terminal 1: Launch full robot system
ros2 launch mtc_executor_servers moveit.launch.py

# Terminal 2: Launch MTC executors
ros2 launch mtc_executor_servers mtc_pick_cube_server.launch.py
ros2 launch mtc_executor_servers mtc_place_cube_server.launch.py

# Terminal 3: Launch robot skills server
ros2 launch robot_skills_servers pick_cube_robot_skill.launch.py

# Terminal 4: Launch API server
colcon build --packages-select robot_skills_api_server robot_skills_api_client
source install/setup.bash
ros2 launch robot_skills_api_server robot_skills_api_server.launch.py

# Terminal 5: Run test scripts (no ROS2 environment needed)
cd src/crl_paper_1/robot_skills_api/test
python test_pick_cube_robot_skill.py
python test_mtc_pick_cube.py
python test_mtc_place_cube.py
```

**Validation:** Visually observe robot performing same motions as when actions are called via ROS2 CLI.

## Package Configuration

### robot_skills_api_server/setup.py

```python
from setuptools import setup
import os
from glob import glob

package_name = 'robot_skills_api_server'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'flask'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@example.com',
    description='Flask server for robot skills API',
    license='TODO',
    entry_points={
        'console_scripts': [
            'robot_skills_api_server = robot_skills_api_server.robot_skills_api_server:main',
        ],
    },
)
```

### robot_skills_api_client/setup.py

```python
from setuptools import setup

package_name = 'robot_skills_api_client'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'requests'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@example.com',
    description='Pure Python client for robot skills API',
    license='TODO',
)
```

## Important Notes

- **robot_skills_api_client MUST NOT import any ROS2 packages** - only requests and standard library
- Server runs in ROS2 environment, client does not
- Server handles all ROS2 message type conversions
- Timeout defaults to 120s (robot actions can take time)
- Test scripts should work from any Python environment (no ROS2 sourcing)
- Both packages use good naming: `RobotSkillsAPIServer`, `RobotSkillsAPIClient`

## Non-Goals

- ❌ Do NOT add async/callback support for now
- ❌ Do NOT add action feedback forwarding
- ❌ Do NOT add streaming responses
- ❌ Do NOT add authentication/authorization
- ❌ Do NOT modify existing action definitions
