"""ROS2 action server for single-shot cube finding pipeline execution."""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import cv_bridge
import numpy as np
import rclpy
import tf2_geometry_msgs
from message_filters import ApproximateTimeSynchronizer, Subscriber
from perception_pipelines import CubeFromFirstPlaneStrategy, CubePipeline
from pipeline_action_msgs.action import FindCube
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from obj_seg_client import SegmentationClient


class FindCubeServer(Node):
    """Action server: prompt in, cube marker out."""

    def __init__(self) -> None:
        super().__init__("find_cube_server")

        self.declare_parameter("segmentation_server_url", "http://localhost:5000")
        self.declare_parameter("rgb_topic", "/k4a/rgb/image_raw")
        self.declare_parameter("depth_topic", "/k4a/depth_to_rgb/image_raw")
        self.declare_parameter("output_topic", "/cube_marker")
        self.declare_parameter("cube_size", 0.04)
        self.declare_parameter("publish_rate", 1.0)
        self.declare_parameter("image_sync_timeout", 5.0)
        self.declare_parameter("target_frame", "world")

        server_url = str(self.get_parameter("segmentation_server_url").value)
        rgb_topic = str(self.get_parameter("rgb_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        cube_size = float(self.get_parameter("cube_size").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.image_sync_timeout = float(self.get_parameter("image_sync_timeout").value)
        self.target_frame = str(self.get_parameter("target_frame").value)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.seg_client = SegmentationClient(server_url=server_url)
        self.cube_pipeline = CubePipeline(CubeFromFirstPlaneStrategy(cube_size=cube_size))

        self.get_logger().info(f"Checking segmentation server at {server_url}...")
        if not self.seg_client.health_check():
            raise RuntimeError(
                f"Segmentation server not reachable at {server_url}. "
                "Start obj_seg_server before launching this node."
            )
        self.get_logger().info("Segmentation server is ready.")

        self.bridge = cv_bridge.CvBridge()

        self._image_lock = threading.Lock()
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth: Optional[np.ndarray] = None
        self._latest_depth_frame: Optional[str] = None

        self._marker_lock = threading.Lock()
        self._latest_marker_msg: Optional[Marker] = None

        self._goal_lock = threading.Lock()
        self._goal_active = False

        self._setup_image_subscribers(rgb_topic, depth_topic)

        self.marker_publisher = self.create_publisher(Marker, output_topic, 10)

        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be > 0")
        self.republish_timer = self.create_timer(1.0 / publish_rate, self._republish_callback)

        self._action_server = ActionServer(
            self,
            FindCube,
            "find_cube",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )

        self.get_logger().info(
            "FindCube action server ready\n"
            f"  Segmentation server: {server_url}\n"
            f"  RGB topic: {rgb_topic}\n"
            f"  Depth topic: {depth_topic}\n"
            f"  Output topic: {output_topic}\n"
            f"  Cube size: {cube_size}"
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

    def _republish_callback(self) -> None:
        """Republish last successful marker at fixed rate for RViz visibility."""
        with self._marker_lock:
            if self._latest_marker_msg is None:
                return
            marker = self._latest_marker_msg
            marker.header.stamp = self.get_clock().now().to_msg()
        self.marker_publisher.publish(marker)

    def _goal_callback(self, goal_request: FindCube.Goal) -> GoalResponse:
        """Reject concurrent goals; accept one active goal at a time."""
        prompt = goal_request.prompt.strip()
        if not prompt:
            self.get_logger().warn("Rejecting empty prompt goal")
            return GoalResponse.REJECT

        with self._goal_lock:
            if self._goal_active:
                self.get_logger().warn(
                    f"Rejecting goal '{goal_request.prompt}' - another goal is already active."
                )
                return GoalResponse.REJECT
            self._goal_active = True

        self.get_logger().info(f"Received goal: prompt='{goal_request.prompt}'")
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        """Accept cancel requests."""
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> FindCube.Result:
        """Run one cube-finding attempt and return action result."""
        result = FindCube.Result()
        feedback = FindCube.Feedback()
        prompt = goal_handle.request.prompt

        try:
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

            feedback.status = "Running cube pipeline..."
            goal_handle.publish_feedback(feedback)

            cube_success, cube, cube_message = self.cube_pipeline.run(pointcloud)
            if not cube_success or cube is None:
                result.success = False
                result.message = f"Cube pipeline failed: {cube_message}"
                if self._is_expected_cube_failure(cube_message):
                    goal_handle.succeed()
                else:
                    goal_handle.abort()
                return result

            feedback.status = "Publishing cube marker..."
            goal_handle.publish_feedback(feedback)

            marker = self._cube_to_marker(cube=cube, frame_id=depth_frame_id)
            with self._marker_lock:
                self._latest_marker_msg = marker
            self.marker_publisher.publish(marker)

            result.success = True
            result.message = f"Published cube marker. {cube_message}"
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

    def _cube_to_marker(self, cube, frame_id: str) -> Marker:
        """Convert Cube object into visualization_msgs/Marker, transformed to target_frame."""
        from geometry_msgs.msg import PoseStamped
        center = cube.get_center()
        rotation = cube.get_rotation()
        quat = Rotation.from_matrix(rotation).as_quat()  # x, y, z, w

        # Build pose in camera frame then transform to target_frame (default: world)
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(center[2])
        pose.pose.orientation.x = float(quat[0])
        pose.pose.orientation.y = float(quat[1])
        pose.pose.orientation.z = float(quat[2])
        pose.pose.orientation.w = float(quat[3])

        try:
            pose = self._tf_buffer.transform(pose, self.target_frame, timeout=rclpy.duration.Duration(seconds=1.0))
            frame_id = self.target_frame
        except Exception as exc:
            self.get_logger().warn(f"TF transform to '{self.target_frame}' failed, publishing in '{frame_id}': {exc}")

        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = frame_id
        marker.ns = "find_cube"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose = pose.pose

        marker.scale.x = float(cube.cube_size)
        marker.scale.y = float(cube.cube_size)
        marker.scale.z = float(cube.cube_size)

        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 0.2
        marker.color.a = 0.5

        return marker


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FindCubeServer()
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
