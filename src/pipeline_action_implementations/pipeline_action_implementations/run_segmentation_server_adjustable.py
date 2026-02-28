"""ROS2 action server for single-shot segmentation pipeline execution with adjustable transforms."""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import cv_bridge
import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from pipeline_action_msgs.action import RunSegmentation
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, PointCloud2, PointField

from obj_seg_client import SegmentationClient


class RunSegmentationServer(Node):
    """Action server: prompt in, object pointcloud out (with adjustable camera-frame transforms)."""

    def __init__(self) -> None:
        super().__init__("run_segmentation_server_adjustable")

        self.declare_parameter("segmentation_server_url", "http://localhost:5000")
        self.declare_parameter("rgb_topic", "/k4a/rgb/image_raw")
        self.declare_parameter("depth_topic", "/k4a/depth_to_rgb/image_raw")
        self.declare_parameter("output_topic", "/obj_points")
        self.declare_parameter("publish_rate", 1.0)
        self.declare_parameter("image_sync_timeout", 5.0)

        # Point cloud transform (camera frame) - translation + rotation
        self.declare_parameter("apply_pc_transform", False)
        self.declare_parameter("pc_transform_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("pc_transform_rpy", [0.0, 0.0, 0.0])

        server_url = str(self.get_parameter("segmentation_server_url").value)
        rgb_topic = str(self.get_parameter("rgb_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self.image_sync_timeout = float(self.get_parameter("image_sync_timeout").value)

        self.seg_client = SegmentationClient(server_url=server_url)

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

        self._pointcloud_lock = threading.Lock()
        self._latest_pointcloud_msg: Optional[PointCloud2] = None

        self._goal_lock = threading.Lock()
        self._goal_active = False

        self._setup_image_subscribers(rgb_topic, depth_topic)

        self.pc_publisher = self.create_publisher(PointCloud2, output_topic, 10)

        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be > 0")
        self.republish_timer = self.create_timer(1.0 / publish_rate, self._republish_callback)

        self._action_server = ActionServer(
            self,
            RunSegmentation,
            "run_segmentation",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )

        self.get_logger().info(
            "RunSegmentation action server ready (adjustable)\n"
            f"  Segmentation server: {server_url}\n"
            f"  RGB topic: {rgb_topic}\n"
            f"  Depth topic: {depth_topic}\n"
            f"  Output topic: {output_topic}"
        )

    def _setup_image_subscribers(self, rgb_topic: str, depth_topic: str) -> None:
        """Create synchronized RGB/depth subscribers."""
        self.rgb_sub = Subscriber(self, Image, rgb_topic, qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, depth_topic, qos_profile=qos_profile_sensor_data)

        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=10,
            slop=0.1,
        )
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
        """Republish last successful pointcloud at fixed rate for RViz visibility."""
        with self._pointcloud_lock:
            if self._latest_pointcloud_msg is None:
                return
            msg = self._latest_pointcloud_msg
            msg.header.stamp = self.get_clock().now().to_msg()
        self.pc_publisher.publish(msg)

    def _goal_callback(self, goal_request: RunSegmentation.Goal) -> GoalResponse:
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

    def _execute_callback(self, goal_handle) -> RunSegmentation.Result:
        """Run one segmentation attempt and return action result."""
        result = RunSegmentation.Result()
        feedback = RunSegmentation.Feedback()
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

            # Apply optional point cloud transform (camera frame only)
            if self.get_parameter("apply_pc_transform").value:
                xyz = np.array(self.get_parameter("pc_transform_xyz").value, dtype=np.float32)
                rpy = np.array(self.get_parameter("pc_transform_rpy").value, dtype=np.float32)

                # Apply rotation if specified
                if np.any(rpy != 0.0):
                    R = Rotation.from_euler("xyz", rpy).as_matrix()
                    pointcloud = (R @ pointcloud.T).T
                    self.get_logger().debug(f"Applied PC rotation (rpy): {rpy}")

                # Apply translation
                if np.any(xyz != 0.0):
                    pointcloud = pointcloud + xyz
                    self.get_logger().debug(f"Applied PC translation: {xyz}")

            feedback.status = "Publishing point cloud..."
            goal_handle.publish_feedback(feedback)

            pc_msg = self._numpy_to_pointcloud2(pointcloud, depth_frame_id)
            with self._pointcloud_lock:
                self._latest_pointcloud_msg = pc_msg
            self.pc_publisher.publish(pc_msg)

            result.success = True
            result.message = f"Published point cloud with {len(pointcloud)} points. {message}"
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
        """Classify non-infra failures that should return SUCCEEDED with success=false."""
        expected_prefixes = (
            "No objects detected matching",
            "All detections filtered by selection strategy",
            "No valid points in point cloud",
        )
        return any(message.startswith(prefix) for prefix in expected_prefixes)

    def _numpy_to_pointcloud2(self, points: np.ndarray, frame_id: str) -> PointCloud2:
        """Convert (N,3) float32 array into PointCloud2."""
        pts = points.astype(np.float32, copy=False)

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.height = 1
        msg.width = int(pts.shape[0])
        msg.is_dense = bool(np.isfinite(pts).all())
        msg.is_bigendian = False
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.data = pts.tobytes()
        return msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RunSegmentationServer()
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
