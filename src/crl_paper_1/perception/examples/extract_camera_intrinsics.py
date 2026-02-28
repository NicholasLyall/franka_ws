"""
Extract camera intrinsics from ROS2 bag or live topic and save to JSON.

This helper extracts the camera matrix (K) from sensor_msgs/CameraInfo
and saves it in a format compatible with test_depth_mask_alignment.py.

Usage:
    # From a bag file
    python extract_camera_intrinsics.py --bag your_bag.db3 --topic /k4a/rgb/camera_info --output camera.json
    
    # From a live topic (requires sourcing ROS2)
    python extract_camera_intrinsics.py --topic /k4a/rgb/camera_info --output camera.json --live
"""

import argparse
import json
import numpy as np


def extract_from_bag(bag_path: str, topic: str) -> dict:
    """Extract camera intrinsics from ROS2 bag."""
    try:
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import Stores, get_typestore
    except ImportError as e:
        print(f"Error: rosbags library not found")
        print(f"Install with: pip install rosbags")
        raise
    
    store = Stores.ROS2_HUMBLE
    typestore = get_typestore(store)
    
    print(f"Opening bag: {bag_path}")
    
    with Reader(bag_path) as reader:
        # Find camera info topic
        found = False
        for connection in reader.connections:
            if connection.topic == topic:
                found = True
                print(f"Found topic: {topic} ({connection.msgtype})")
                break
        
        if not found:
            print(f"Error: Topic {topic} not found in bag")
            print("Available topics:")
            for conn in reader.connections:
                print(f"  {conn.topic} ({conn.msgtype})")
            return None
        
        # Read first message
        for connection, timestamp, rawdata in reader.messages():
            if connection.topic == topic:
                msg = typestore.deserialize_cdr(rawdata, connection.msgtype)
                
                intrinsics = {
                    'width': msg.width,
                    'height': msg.height,
                    'fx': msg.k[0],
                    'fy': msg.k[4],
                    'cx': msg.k[2],
                    'cy': msg.k[5],
                    'K': [
                        [msg.k[0], msg.k[1], msg.k[2]],
                        [msg.k[3], msg.k[4], msg.k[5]],
                        [msg.k[6], msg.k[7], msg.k[8]]
                    ],
                    'distortion_model': msg.distortion_model,
                    'D': list(msg.d),
                    'frame_id': msg.header.frame_id
                }
                
                return intrinsics
    
    print("Error: No CameraInfo messages found in bag")
    return None


def extract_from_topic(topic: str, timeout: float = 5.0) -> dict:
    """Extract camera intrinsics from live ROS2 topic."""
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo
    except ImportError:
        print("Error: ROS2 Python libraries not found")
        print("Make sure to source your ROS2 workspace:")
        print("  source /opt/ros/humble/setup.bash")
        raise
    
    class CameraInfoListener(Node):
        def __init__(self, topic_name):
            super().__init__('camera_info_listener')
            self.intrinsics = None
            self.subscription = self.create_subscription(
                CameraInfo,
                topic_name,
                self.callback,
                10
            )
        
        def callback(self, msg):
            if self.intrinsics is None:
                self.intrinsics = {
                    'width': msg.width,
                    'height': msg.height,
                    'fx': msg.k[0],
                    'fy': msg.k[4],
                    'cx': msg.k[2],
                    'cy': msg.k[5],
                    'K': [
                        [msg.k[0], msg.k[1], msg.k[2]],
                        [msg.k[3], msg.k[4], msg.k[5]],
                        [msg.k[6], msg.k[7], msg.k[8]]
                    ],
                    'distortion_model': msg.distortion_model,
                    'D': list(msg.d),
                    'frame_id': msg.header.frame_id
                }
                print(f"Received camera info from: {msg.header.frame_id}")
    
    print(f"Listening to topic: {topic}")
    print(f"Timeout: {timeout}s")
    
    rclpy.init()
    node = CameraInfoListener(topic)
    
    import time
    start_time = time.time()
    while rclpy.ok() and node.intrinsics is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - start_time > timeout:
            print(f"Error: No message received within {timeout}s")
            break
    
    intrinsics = node.intrinsics
    node.destroy_node()
    rclpy.shutdown()
    
    return intrinsics


def main():
    parser = argparse.ArgumentParser(
        description='Extract camera intrinsics from ROS2 data',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # From bag file (no ROS needed)
  python extract_camera_intrinsics.py \\
      --bag data.db3 \\
      --topic /k4a/rgb/camera_info \\
      --output rgb_intrinsics.json
  
  # From live topic (requires sourced ROS2)
  source /opt/ros/humble/setup.bash
  python extract_camera_intrinsics.py \\
      --topic /k4a/rgb/camera_info \\
      --output rgb_intrinsics.json \\
      --live
        """
    )
    
    parser.add_argument('--topic', type=str, required=True,
                       help='CameraInfo topic name')
    parser.add_argument('--output', type=str, required=True,
                       help='Output JSON file path')
    
    # Source selection
    source_group = parser.add_mutually_exclusive_group(required=True)
    source_group.add_argument('--bag', type=str,
                             help='ROS2 bag file path')
    source_group.add_argument('--live', action='store_true',
                             help='Read from live topic')
    
    parser.add_argument('--timeout', type=float, default=5.0,
                       help='Timeout for live topic (seconds)')
    
    args = parser.parse_args()
    
    # Extract intrinsics
    if args.bag:
        intrinsics = extract_from_bag(args.bag, args.topic)
    else:
        intrinsics = extract_from_topic(args.topic, args.timeout)
    
    if intrinsics is None:
        print("Failed to extract camera intrinsics")
        return 1
    
    # Display
    print("\nCamera Intrinsics:")
    print(f"  Resolution: {intrinsics['width']} x {intrinsics['height']}")
    print(f"  fx: {intrinsics['fx']:.2f}")
    print(f"  fy: {intrinsics['fy']:.2f}")
    print(f"  cx: {intrinsics['cx']:.2f}")
    print(f"  cy: {intrinsics['cy']:.2f}")
    print(f"  Frame ID: {intrinsics['frame_id']}")
    print(f"  Distortion: {intrinsics['distortion_model']}")
    
    # Save
    with open(args.output, 'w') as f:
        json.dump(intrinsics, f, indent=2)
    
    print(f"\nSaved to: {args.output}")
    return 0


if __name__ == "__main__":
    exit(main())
