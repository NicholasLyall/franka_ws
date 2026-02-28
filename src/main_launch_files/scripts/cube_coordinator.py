#!/usr/bin/env python3
"""
Cube Coordinator — interactive CLI for finding and picking cubes.

Starts the Flask segmentation server automatically, then presents a CLI.
Run after robot.launch.py:
  source /home/wah-hoo-wa/franka_ws/install/setup.bash
  python3 /home/wah-hoo-wa/franka_ws/src/main_launch_files/scripts/cube_coordinator.py

Commands:
  find cube          — detect cube, print world-frame position, publish /cube_marker
  find and pick cube — detect cube, then send pick goal to robot
  quit
"""
import subprocess
import threading
import time
from typing import Optional

import cv_bridge
import numpy as np
import rclpy
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from mtc_executor_interfaces.action import PickCube
from obj_seg_client import SegmentationClient
from perception_pipelines import CubeFromFirstPlaneStrategy, CubePipeline
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

CUBE_SIZE = 0.04
SERVER_URL = 'http://localhost:5000'
RGB_TOPIC = '/k4a/rgb/image_raw'
DEPTH_TOPIC = '/k4a/depth_to_rgb/image_raw'
TARGET_FRAME = 'world'

VENV_PYTHON = '/home/wah-hoo-wa/franka_ws/perception_venv/bin/python'
OBJ_SEG_SERVER_DIR = (
    '/home/wah-hoo-wa/franka_ws/nicholasPercep/franka_kinect_ws'
    '/src/crl_paper_1/perception/obj_seg_server'
)
OBJ_SEG_SERVER_SCRIPT = 'obj_seg_server.py'
OBJ_SEG_SERVER_CONFIG = 'config/server.yaml'


class CubeCoordinator(Node):

    def __init__(self):
        super().__init__('cube_coordinator')

        self.seg_client = SegmentationClient(server_url=SERVER_URL, timeout=120.0)
        self.cube_pipeline = CubePipeline(CubeFromFirstPlaneStrategy(cube_size=CUBE_SIZE))

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.bridge = cv_bridge.CvBridge()
        self._image_lock = threading.Lock()
        self._latest_rgb = None
        self._latest_depth = None
        self._latest_depth_frame = None

        rgb_sub = Subscriber(self, Image, RGB_TOPIC, qos_profile=qos_profile_sensor_data)
        depth_sub = Subscriber(self, Image, DEPTH_TOPIC, qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([rgb_sub, depth_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self._image_callback)

        self.marker_pub = self.create_publisher(Marker, '/cube_marker', 10)
        self._pick_client = ActionClient(self, PickCube, 'mtc_pick_cube')

    def _image_callback(self, rgb_msg, depth_msg):
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
            with self._image_lock:
                self._latest_rgb = rgb
                self._latest_depth = depth
                self._latest_depth_frame = depth_msg.header.frame_id
        except Exception as e:
            self.get_logger().warn(f'Image error: {e}')

    def _wait_future(self, future, timeout=60.0):
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            time.sleep(0.05)
        return future.done()

    def find_cube(self, color: str) -> Optional[PoseStamped]:
        prompt = f'{color} cube'

        print(f'  Waiting for camera images...')
        deadline = time.time() + 10.0
        while time.time() < deadline:
            with self._image_lock:
                if self._latest_rgb is not None and self._latest_depth is not None:
                    rgb = self._latest_rgb.copy()
                    depth = self._latest_depth.copy()
                    depth_frame = self._latest_depth_frame
                    break
            time.sleep(0.1)
        else:
            print('  ERROR: Timed out waiting for camera images. Is robot.launch.py running?')
            return None

        if depth.dtype != np.float32:
            print(f'  ERROR: Depth dtype is {depth.dtype}, expected float32.')
            return None

        print(f'  Running segmentation for "{prompt}"...')
        success, pointcloud, message = self.seg_client.detect_object(
            prompt=prompt, rgb_image=rgb, depth_image=depth)

        if not success or pointcloud is None or len(pointcloud) == 0:
            print(f'  Segmentation failed: {message}')
            return None

        print('  Fitting cube to point cloud...')
        cube_success, cube, cube_message = self.cube_pipeline.run(pointcloud)
        if not cube_success or cube is None:
            print(f'  Cube pipeline failed: {cube_message}')
            return None

        center = cube.get_center()
        print(f'  Cube in camera frame ({depth_frame}):  x={center[0]:.4f}  y={center[1]:.4f}  z={center[2]:.4f}')
        quat = Rotation.from_matrix(cube.get_rotation()).as_quat()

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = depth_frame
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(center[2])
        pose.pose.orientation.x = float(quat[0])
        pose.pose.orientation.y = float(quat[1])
        pose.pose.orientation.z = float(quat[2])
        pose.pose.orientation.w = float(quat[3])

        try:
            world_pose = self._tf_buffer.transform(
                pose, TARGET_FRAME, timeout=rclpy.duration.Duration(seconds=2.0))
        except Exception as e:
            print(f'  TF transform to world failed: {e}')
            return None

        world_pose.pose.position.z += 0.04  # lift cube center above table surface

        p = world_pose.pose.position
        print(f'  Cube found:  x={p.x:.4f}  y={p.y:.4f}  z={p.z:.4f}  (world frame)')

        marker = Marker()
        marker.header = world_pose.header
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'cube_coordinator'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = world_pose.pose
        marker.scale.x = marker.scale.y = marker.scale.z = float(CUBE_SIZE)
        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 0.2
        marker.color.a = 0.5
        self.marker_pub.publish(marker)

        return world_pose

    def pick_cube(self, world_pose: PoseStamped) -> bool:
        print('  Connecting to pick action server...')
        if not self._pick_client.wait_for_server(timeout_sec=5.0):
            print('  ERROR: /mtc_pick_cube not available. Is robot.launch.py running?')
            return False

        goal = PickCube.Goal()
        goal.target_pose = world_pose
        goal.side_length = float(CUBE_SIZE)

        print('  Sending pick goal...')
        goal_future = self._pick_client.send_goal_async(goal)
        if not self._wait_future(goal_future, timeout=10.0):
            print('  ERROR: Pick goal send timed out.')
            return False

        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            print('  Pick goal rejected by server.')
            return False

        print('  Executing pick... (waiting for result)')
        result_future = goal_handle.get_result_async()
        if not self._wait_future(result_future, timeout=120.0):
            print('  ERROR: Pick timed out.')
            return False

        result = result_future.result().result
        if result.success:
            print('  Pick succeeded.')
            return True
        else:
            print(f'  Pick failed: {result.error_message}')
            return False


def start_flask_server():
    """Start Flask segmentation server as a subprocess and wait until ready."""
    print('Starting Flask segmentation server (loading models, please wait)...')
    proc = subprocess.Popen(
        [VENV_PYTHON, OBJ_SEG_SERVER_SCRIPT, '--config', OBJ_SEG_SERVER_CONFIG],
        cwd=OBJ_SEG_SERVER_DIR,
    )

    client = SegmentationClient(server_url=SERVER_URL)
    deadline = time.time() + 120.0
    while time.time() < deadline:
        if proc.poll() is not None:
            print('ERROR: Flask server process exited unexpectedly.')
            return None
        if client.health_check():
            print('Flask server ready.')
            return proc
        time.sleep(2.0)

    print('ERROR: Flask server did not become ready within 120s.')
    proc.terminate()
    return None


def main():
    flask_proc = start_flask_server()
    if flask_proc is None:
        return

    rclpy.init()
    node = CubeCoordinator()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print('\nCube Coordinator ready.')
    print('Commands:  find cube  |  find and pick cube  |  quit\n')

    while rclpy.ok():
        try:
            cmd = input('> ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if cmd == 'quit':
            break

        elif cmd in ('find cube', 'find and pick cube'):
            color = input('  Color: ').strip()
            if not color:
                print('  No color entered.')
                continue

            pose = node.find_cube(color)

            if pose is None:
                continue

            if cmd == 'find and pick cube':
                node.pick_cube(pose)

        else:
            print("  Unknown command. Try 'find cube', 'find and pick cube', or 'quit'")

    node.destroy_node()
    rclpy.shutdown()
    flask_proc.terminate()


if __name__ == '__main__':
    main()
