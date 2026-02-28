#!/usr/bin/env python3
"""
Converts Azure Kinect BGRA images to rectified BGR so aruco_opencv gets
accurate pose estimates. Subscribes to /k4a/rgb/image_raw and
/k4a/rgb/camera_info with RELIABLE+TRANSIENT_LOCAL QoS (matching the Kinect
driver), rectifies using the camera intrinsics, and publishes on
/k4a/rgb/image_bgr.
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


class BgraToBgr(Node):
    def __init__(self):
        super().__init__('bgra_to_bgr')
        self._bridge = CvBridge()
        self._camera_matrix = None
        self._dist_coeffs = None
        self._map1 = None
        self._map2 = None

        kinect_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._pub = self.create_publisher(Image, '/k4a/rgb/image_bgr', 10)
        self.create_subscription(CameraInfo, '/k4a/rgb/camera_info', self._info_cb, kinect_qos)
        self.create_subscription(Image, '/k4a/rgb/image_raw', self._cb, kinect_qos)
        self.get_logger().info('bgra_to_bgr ready (with rectification)')

    def _info_cb(self, msg: CameraInfo):
        if self._map1 is not None:
            return  # already built
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.array(msg.d, dtype=np.float64)
        self._camera_matrix = K
        self._dist_coeffs = D
        self._map1, self._map2 = cv2.initUndistortRectifyMap(
            K, D, None, K, (msg.width, msg.height), cv2.CV_16SC2
        )
        self.get_logger().info('Rectification maps built')

    def _cb(self, msg: Image):
        img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self._map1 is not None:
            img = cv2.remap(img, self._map1, self._map2, cv2.INTER_LINEAR)
        out = self._bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = BgraToBgr()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
