"""Flask server exposing robot skill and MTC executor actions via HTTP."""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from flask import Flask, request, jsonify
import threading
import time
from typing import Dict, Any, Tuple

from robot_skills_interfaces.action import PickCubeRobotSkill, StackCubeRobotSkill
from mtc_executor_interfaces.action import MTCPlaceCube, MTCPullCube, PickCube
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
        self.stack_cube_skill_client = ActionClient(
            self, StackCubeRobotSkill, '/stack_cube_robot_skill'
        )
        self.mtc_place_cube_client = ActionClient(
            self, MTCPlaceCube, '/mtc_place_cube'
        )
        self.mtc_pull_cube_client = ActionClient(
            self, MTCPullCube, '/mtc_pull_cube'
        )
        self.mtc_pick_cube_client = ActionClient(
            self, PickCube, '/mtc_pick_cube'
        )

        self.get_logger().info("Waiting for action servers...")

        # Wait for action servers with timeout
        timeout_sec = 30.0
        if not self.pick_cube_skill_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("PickCubeRobotSkill action server not available")
        if not self.stack_cube_skill_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("StackCubeRobotSkill action server not available")
        if not self.mtc_place_cube_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("MTCPlaceCube action server not available")
        if not self.mtc_pull_cube_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("MTCPullCube action server not available")
        if not self.mtc_pick_cube_client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().warn("PickCube action server not available")

        self.get_logger().info("RobotSkillsAPIServer initialized")

    def pick_cube_robot_skill(self, prompt: str, cube_size: float) -> Tuple[bool, str]:
        """Execute PickCubeRobotSkill action."""
        goal = PickCubeRobotSkill.Goal()
        goal.prompt = prompt
        goal.cube_size = cube_size

        return self._execute_action(self.pick_cube_skill_client, goal, "PickCubeRobotSkill")

    def stack_cube_robot_skill(
        self,
        prompt: str,
        base_cube_size: float,
        picked_cube_size: float
    ) -> Tuple[bool, str]:
        """Execute StackCubeRobotSkill action."""
        goal = StackCubeRobotSkill.Goal()
        goal.prompt = prompt
        goal.base_cube_size = base_cube_size
        goal.picked_cube_size = picked_cube_size

        return self._execute_action(self.stack_cube_skill_client, goal, "StackCubeRobotSkill")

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

    def mtc_pull_cube(self, payload: Dict[str, Any]) -> Tuple[bool, str]:
        """Execute MTCPullCube action."""
        goal = MTCPullCube.Goal()

        # Parse cube_pose
        pose_data = payload["cube_pose"]
        goal.cube_pose = PoseStamped()
        goal.cube_pose.header = Header()
        goal.cube_pose.header.frame_id = pose_data["header"]["frame_id"]

        pose = pose_data["pose"]
        goal.cube_pose.pose = Pose()
        goal.cube_pose.pose.position = Point(
            x=pose["position"]["x"],
            y=pose["position"]["y"],
            z=pose["position"]["z"]
        )
        goal.cube_pose.pose.orientation = Quaternion(
            x=pose["orientation"]["x"],
            y=pose["orientation"]["y"],
            z=pose["orientation"]["z"],
            w=pose["orientation"]["w"]
        )

        goal.cube_size = payload["cube_size"]
        goal.min_pull_distance = payload["min_pull_distance"]
        goal.max_pull_distance = payload["max_pull_distance"]

        return self._execute_action(self.mtc_pull_cube_client, goal, "MTCPullCube")

    def _execute_action(self, client, goal, action_name: str) -> Tuple[bool, str]:
        """
        Execute an action and wait for result.

        Uses polling loops instead of rclpy.spin_until_future_complete() because
        rclpy.spin() already runs in a background thread. Double-spinning the
        same node from the Flask handler thread would deadlock.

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

        # Poll for goal acceptance (background spin thread delivers the callback)
        start = time.time()
        while not send_goal_future.done():
            if time.time() - start > 10.0:
                break
            time.sleep(0.1)

        if not send_goal_future.done() or send_goal_future.result() is None:
            return False, f"{action_name}: Goal send timeout"

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            return False, f"{action_name}: Goal rejected by server"

        self.get_logger().info(f"{action_name} goal accepted, waiting for result...")

        # Wait for result (no hard timeout -- robot actions can be slow)
        result_future = goal_handle.get_result_async()

        while not result_future.done():
            time.sleep(0.5)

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

    @app.route('/stack_cube_robot_skill', methods=['POST'])
    def stack_cube_robot_skill():
        """Execute StackCubeRobotSkill action."""
        data = request.json
        success, message = ros_node.stack_cube_robot_skill(
            prompt=data['prompt'],
            base_cube_size=data['base_cube_size'],
            picked_cube_size=data['picked_cube_size']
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

    @app.route('/mtc_pull_cube', methods=['POST'])
    def mtc_pull_cube():
        """Execute MTCPullCube action."""
        data = request.json
        success, error_message = ros_node.mtc_pull_cube(data)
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
