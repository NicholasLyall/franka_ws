"""ROS2 action server for stack cube robot skill (perception + MTC execution)."""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import cv_bridge
import numpy as np
import rclpy
import rclpy.duration
import rclpy.time
from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from mtc_executor_interfaces.action import MTCPlaceCube
from perception_pipelines import CubeFromFirstPlaneStrategy, CubePipeline
from perception_pipelines.cube_pipeline import Cube
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_skills_interfaces.action import StackCubeRobotSkill
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from obj_seg_client import SegmentationClient


class StackCubeRobotSkillServer(Node):
    """Action server: prompt + cube sizes in, perception + MTC place execution out."""

    def __init__(self) -> None:
        super().__init__("stack_cube_robot_skill_server")

        self.declare_parameter("segmentation_server_url", "http://localhost:5000")
        self.declare_parameter("rgb_topic", "/k4a/rgb/image_raw")
        self.declare_parameter("depth_topic", "/k4a/depth_to_rgb/image_raw")
        self.declare_parameter("image_sync_timeout", 5.0)

        # Point cloud transform (camera frame) - translation + rotation
        self.declare_parameter("apply_pc_transform", False)
        self.declare_parameter("pc_transform_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("pc_transform_rpy", [0.0, 0.0, 0.0])

        # Cube pose adjustments (world frame)
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("project_to_world_xy", True)
        self.declare_parameter("cube_transform_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("cube_transform_rpy", [0.0, 0.0, 0.0])

        # MTC action parameters
        self.declare_parameter("mtc_place_cube_action_name", "/mtc_place_cube")
        self.declare_parameter("mtc_action_timeout", 120.0)

        # Load core parameters
        server_url = str(self.get_parameter("segmentation_server_url").value)
        rgb_topic = str(self.get_parameter("rgb_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        self.image_sync_timeout = float(self.get_parameter("image_sync_timeout").value)

        # Load adjustment parameters
        self.apply_pc_transform = bool(self.get_parameter("apply_pc_transform").value)
        self.pc_transform_xyz = self.get_parameter("pc_transform_xyz").value
        self.pc_transform_rpy = self.get_parameter("pc_transform_rpy").value
        self.world_frame = str(self.get_parameter("world_frame").value)
        self.project_to_world_xy = bool(self.get_parameter("project_to_world_xy").value)
        self.cube_transform_xyz = self.get_parameter("cube_transform_xyz").value
        self.cube_transform_rpy = self.get_parameter("cube_transform_rpy").value

        # Load MTC parameters
        mtc_action_name = str(self.get_parameter("mtc_place_cube_action_name").value)
        self.mtc_action_timeout = float(self.get_parameter("mtc_action_timeout").value)

        # Segmentation client
        self.seg_client = SegmentationClient(server_url=server_url)

        self.get_logger().info(f"Checking segmentation server at {server_url}...")
        if not self.seg_client.health_check():
            raise RuntimeError(
                f"Segmentation server not reachable at {server_url}. "
                "Start obj_seg_server before launching this node."
            )
        self.get_logger().info("Segmentation server is ready.")

        self.bridge = cv_bridge.CvBridge()

        # TF2 for world frame transforms
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._image_lock = threading.Lock()
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth: Optional[np.ndarray] = None
        self._latest_depth_frame: Optional[str] = None

        self._goal_lock = threading.Lock()
        self._goal_active = False

        self._setup_image_subscribers(rgb_topic, depth_topic)

        # MTC place cube action client
        self._mtc_action_client = ActionClient(self, MTCPlaceCube, mtc_action_name)

        self._action_server = ActionServer(
            self,
            StackCubeRobotSkill,
            "stack_cube_robot_skill",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )

        self.get_logger().info(
            "StackCubeRobotSkill action server ready\n"
            f"  Segmentation server: {server_url}\n"
            f"  RGB topic: {rgb_topic}\n"
            f"  Depth topic: {depth_topic}\n"
            f"  Image sync timeout: {self.image_sync_timeout} s\n"
            f"  Apply PC transform: {self.apply_pc_transform}\n"
            f"  PC transform XYZ: {self.pc_transform_xyz}\n"
            f"  PC transform RPY: {self.pc_transform_rpy}\n"
            f"  World frame: {self.world_frame}\n"
            f"  Project to world XY: {self.project_to_world_xy}\n"
            f"  Cube transform XYZ: {self.cube_transform_xyz}\n"
            f"  Cube transform RPY: {self.cube_transform_rpy}\n"
            f"  MTC action: {mtc_action_name}\n"
            f"  MTC action timeout: {self.mtc_action_timeout} s"
        )

    def _setup_image_subscribers(self, rgb_topic: str, depth_topic: str) -> None:
        """Create synchronized RGB/depth subscribers."""
        self.rgb_sub = Subscriber(self, Image, rgb_topic, qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, depth_topic, qos_profile=qos_profile_sensor_data)

        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self._sync_image_callback)

    def _sync_image_callback(self, rgb_msg: Image, depth_msg: Image) -> None:
        """Store latest synchronized image pair and depth frame id."""
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            with self._image_lock:
                self._latest_rgb = rgb
                self._latest_depth = depth
                self._latest_depth_frame = depth_msg.header.frame_id
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Image conversion failed: {exc}")

    def _goal_callback(self, goal_request: StackCubeRobotSkill.Goal) -> GoalResponse:
        """Reject concurrent goals; accept one active goal at a time."""
        prompt = goal_request.prompt.strip()
        if not prompt:
            self.get_logger().warn("Rejecting empty prompt goal")
            return GoalResponse.REJECT

        if goal_request.base_cube_size <= 0.0:
            self.get_logger().warn(
                f"Rejecting goal with invalid base_cube_size={goal_request.base_cube_size}"
            )
            return GoalResponse.REJECT

        if goal_request.picked_cube_size <= 0.0:
            self.get_logger().warn(
                f"Rejecting goal with invalid picked_cube_size={goal_request.picked_cube_size}"
            )
            return GoalResponse.REJECT

        with self._goal_lock:
            if self._goal_active:
                self.get_logger().warn(
                    f"Rejecting goal '{goal_request.prompt}' - another goal is already active."
                )
                return GoalResponse.REJECT
            self._goal_active = True

        self.get_logger().info(
            "Received goal: "
            f"prompt='{goal_request.prompt}', "
            f"base_cube_size={goal_request.base_cube_size}, "
            f"picked_cube_size={goal_request.picked_cube_size}"
        )
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        """Accept cancel requests."""
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> StackCubeRobotSkill.Result:
        """Run full stack cube pipeline: perception -> MTC execution."""
        result = StackCubeRobotSkill.Result()
        feedback = StackCubeRobotSkill.Feedback()
        prompt = goal_handle.request.prompt
        base_cube_size = float(goal_handle.request.base_cube_size)
        picked_cube_size = float(goal_handle.request.picked_cube_size)

        try:
            # --- Perception Pipeline ---

            feedback.status = "Waiting for synchronized camera images..."
            goal_handle.publish_feedback(feedback)

            snapshot = self._wait_for_images(goal_handle)
            if goal_handle.is_cancel_requested:
                result.success = False
                result.message = "Goal canceled while waiting for synchronized camera images"
                goal_handle.canceled()
                return result

            if snapshot is None:
                result.success = False
                result.message = (
                    f"Timed out waiting for camera images after {self.image_sync_timeout}s. "
                    f"Check topics: rgb={self.get_parameter('rgb_topic').value}, "
                    f"depth={self.get_parameter('depth_topic').value}"
                )
                goal_handle.abort()
                return result

            rgb_image, depth_image, depth_frame_id = snapshot

            if goal_handle.is_cancel_requested:
                result.success = False
                result.message = "Goal canceled before segmentation started"
                goal_handle.canceled()
                return result

            if depth_image.dtype != np.float32:
                result.success = False
                result.message = (
                    f"Unexpected depth image dtype: {depth_image.dtype}. "
                    "Expected float32 (32FC1). "
                    "Check that the correct depth topic is configured."
                )
                goal_handle.abort()
                return result

            feedback.status = f"Running segmentation for prompt: '{prompt}'..."
            goal_handle.publish_feedback(feedback)

            success, pointcloud, message = self.seg_client.detect_object(
                prompt=prompt,
                rgb_image=rgb_image,
                depth_image=depth_image,
            )

            if not success:
                result.success = False
                result.message = f"Segmentation failed: {message}"
                if self._is_expected_segmentation_failure(message):
                    goal_handle.succeed()
                else:
                    goal_handle.abort()
                return result

            if pointcloud is None or pointcloud.ndim != 2 or pointcloud.shape[1] != 3:
                result.success = False
                result.message = "Segmentation client returned invalid pointcloud shape"
                goal_handle.abort()
                return result

            if len(pointcloud) == 0:
                result.success = False
                result.message = "Segmentation returned empty pointcloud"
                goal_handle.succeed()
                return result

            # Apply optional point cloud transform (camera frame only)
            if self.apply_pc_transform:
                pc_transform_xyz = np.array(self.pc_transform_xyz, dtype=np.float32)
                pc_transform_rpy = np.array(self.pc_transform_rpy, dtype=np.float32)

                # Apply rotation if specified
                if np.any(pc_transform_rpy != 0.0):
                    R = Rotation.from_euler("xyz", pc_transform_rpy).as_matrix()
                    pointcloud = (R @ pointcloud.T).T
                    self.get_logger().debug(f"Applied PC rotation (rpy): {pc_transform_rpy}")

                # Apply translation
                if np.any(pc_transform_xyz != 0.0):
                    pointcloud = pointcloud + pc_transform_xyz
                    self.get_logger().debug(f"Applied PC translation: {pc_transform_xyz}")

            feedback.status = "Running cube pipeline..."
            goal_handle.publish_feedback(feedback)

            cube_pipeline = CubePipeline(CubeFromFirstPlaneStrategy(cube_size=base_cube_size))
            cube_success, cube, cube_message = cube_pipeline.run(pointcloud)
            if not cube_success or cube is None:
                result.success = False
                result.message = f"Cube pipeline failed: {cube_message}"
                if self._is_expected_cube_failure(cube_message):
                    goal_handle.succeed()
                else:
                    goal_handle.abort()
                return result

            # ALWAYS transform cube to world frame
            world_frame = self.world_frame
            cube_world = self._transform_cube_to_world(cube, depth_frame_id, world_frame)
            if cube_world is None:
                result.success = False
                result.message = f"Failed to transform cube from {depth_frame_id} to {world_frame}"
                goal_handle.abort()
                return result
            cube = cube_world

            # Optional: Project to world XY-plane (remove roll/pitch, keep yaw)
            if self.project_to_world_xy:
                cube = self._project_cube_to_xy_plane(cube)
                self.get_logger().debug("Projected cube to world XY-plane")

            # Add stacking Z-offset before optional cube adjustments.
            z_offset = (base_cube_size + picked_cube_size) / 2.0
            cube.pose[2, 3] += z_offset
            self.get_logger().debug(f"Added stacking Z-offset: {z_offset}m")

            # Apply cube pose adjustments (world frame)
            cube_transform_xyz = np.array(self.cube_transform_xyz, dtype=np.float32)
            cube_transform_rpy = np.array(self.cube_transform_rpy, dtype=np.float32)

            # Apply rotation if specified
            if np.any(cube_transform_rpy != 0.0):
                R = Rotation.from_euler("xyz", cube_transform_rpy).as_matrix()
                T = np.eye(4)
                T[:3, :3] = R
                cube = cube.transform(T)
                self.get_logger().debug(f"Applied cube rotation (rpy): {cube_transform_rpy}")

            # Apply translation
            if np.any(cube_transform_xyz != 0.0):
                cube.pose[:3, 3] += cube_transform_xyz
                self.get_logger().debug(f"Applied cube translation: {cube_transform_xyz}")

            # --- MTC Execution ---

            feedback.status = "Calling MTC place cube action..."
            goal_handle.publish_feedback(feedback)

            place_cube_goal = self._cube_to_mtc_goal(cube, world_frame, picked_cube_size)

            # Send goal to MTC action server (polling loop to avoid deadlock in MultiThreadedExecutor)
            send_goal_future = self._mtc_action_client.send_goal_async(place_cube_goal)

            start = time.time()
            while not send_goal_future.done():
                if time.time() - start > 10.0:
                    break
                time.sleep(0.1)

            if not send_goal_future.done() or send_goal_future.result() is None:
                result.success = False
                result.message = "Failed to send goal to MTC place cube action server"
                goal_handle.abort()
                return result

            mtc_goal_handle = send_goal_future.result()
            if not mtc_goal_handle.accepted:
                result.success = False
                result.message = "MTC place cube action server rejected the goal"
                goal_handle.succeed()
                return result

            feedback.status = "MTC execution in progress..."
            goal_handle.publish_feedback(feedback)

            # Wait for MTC result (polling loop, no forwarding of MTC feedback)
            get_result_future = mtc_goal_handle.get_result_async()

            start = time.time()
            while not get_result_future.done():
                if time.time() - start > self.mtc_action_timeout:
                    break
                time.sleep(0.5)

            if not get_result_future.done() or get_result_future.result() is None:
                result.success = False
                result.message = f"MTC place cube action timed out after {self.mtc_action_timeout}s"
                goal_handle.abort()
                return result

            mtc_result = get_result_future.result().result
            if mtc_result.success:
                result.success = True
                result.message = "Cube stacked successfully"
                goal_handle.succeed()
            else:
                result.success = False
                result.message = f"MTC place cube failed: {mtc_result.error_message}"
                goal_handle.succeed()

            return result

        except Exception as exc:  # noqa: BLE001
            result.success = False
            result.message = f"Unhandled server error: {exc}"
            goal_handle.abort()
            return result

        finally:
            with self._goal_lock:
                self._goal_active = False

    def _wait_for_images(self, goal_handle) -> Optional[Tuple[np.ndarray, np.ndarray, str]]:
        """Wait for synchronized image pair up to timeout."""
        start = time.time()

        while True:
            if goal_handle.is_cancel_requested:
                return None

            with self._image_lock:
                if self._latest_rgb is not None and self._latest_depth is not None:
                    frame_id = self._latest_depth_frame or ""
                    return self._latest_rgb.copy(), self._latest_depth.copy(), frame_id

            if time.time() - start > self.image_sync_timeout:
                return None

            time.sleep(0.1)

    @staticmethod
    def _is_expected_segmentation_failure(message: str) -> bool:
        """Classify non-infra segmentation failures."""
        expected_prefixes = (
            "No objects detected matching",
            "All detections filtered by selection strategy",
            "No valid points in point cloud",
        )
        return any(message.startswith(prefix) for prefix in expected_prefixes)

    @staticmethod
    def _is_expected_cube_failure(message: str) -> bool:
        """Classify non-infra cube pipeline failures."""
        return message.startswith("No cube found in pointcloud")

    def _transform_cube_to_world(self, cube: Cube, source_frame: str, target_frame: str) -> Optional[Cube]:
        """
        Transform cube pose from source frame to target frame using TF2.

        Args:
            cube: Cube object from perception_pipelines
            source_frame: Source frame ID (camera frame)
            target_frame: Target frame ID (world frame)

        Returns:
            New Cube object in target frame, or None if transform fails
        """
        try:
            # Lookup transform with timeout
            transform = self.tf_buffer.lookup_transform(
                target_frame, source_frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)
            )

            # Extract transform components
            trans = transform.transform.translation
            rot = transform.transform.rotation

            # Build 4x4 transform matrix
            R = Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]).as_matrix()
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = [trans.x, trans.y, trans.z]

            # Apply transform using cube's transform method
            return cube.transform(T)

        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Cube TF2 transform failed: {e}")
            return None

    def _project_cube_to_xy_plane(self, cube: Cube) -> Cube:
        """
        Project cube orientation to world XY-plane (gravity-aligned).

        Removes roll and pitch, keeps yaw and position unchanged.

        Args:
            cube: Cube object in world frame

        Returns:
            New Cube object with projected orientation
        """
        # Extract current rotation and position
        R = cube.get_rotation()
        position = cube.get_center()

        # Decompose to euler angles (XYZ intrinsic)
        rot = Rotation.from_matrix(R)
        euler = rot.as_euler("xyz", degrees=False)

        # Keep only yaw (Z rotation), zero out roll and pitch
        yaw = euler[2]
        R_projected = Rotation.from_euler("z", yaw).as_matrix()

        # Build new pose matrix
        pose = np.eye(4)
        pose[:3, :3] = R_projected
        pose[:3, 3] = position

        return Cube(pose, cube.cube_size)

    def _cube_to_pose_stamped(self, cube: Cube, frame_id: str) -> PoseStamped:
        """Convert Cube object into geometry_msgs/PoseStamped."""
        center = cube.get_center()
        rotation = cube.get_rotation()
        quat = Rotation.from_matrix(rotation).as_quat()  # x, y, z, w

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.header.frame_id = frame_id

        pose_stamped.pose.position.x = float(center[0])
        pose_stamped.pose.position.y = float(center[1])
        pose_stamped.pose.position.z = float(center[2])
        pose_stamped.pose.orientation.x = float(quat[0])
        pose_stamped.pose.orientation.y = float(quat[1])
        pose_stamped.pose.orientation.z = float(quat[2])
        pose_stamped.pose.orientation.w = float(quat[3])

        return pose_stamped

    def _cube_to_mtc_goal(self, cube: Cube, frame_id: str, picked_cube_size: float) -> MTCPlaceCube.Goal:
        """Convert Cube object to MTCPlaceCube action goal."""
        goal = MTCPlaceCube.Goal()
        goal.cube_place_pose = self._cube_to_pose_stamped(cube, frame_id)
        goal.side_length = float(picked_cube_size)
        return goal


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StackCubeRobotSkillServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
