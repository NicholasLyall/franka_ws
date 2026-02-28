"""Manual test for obj_seg_client against a running server."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from obj_seg_client import SegmentationClient


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--server", default="http://localhost:5000")
    parser.add_argument("--image", required=True, help="Path to RGB image")
    parser.add_argument("--depth", required=True, help="Path to depth image")
    parser.add_argument("--prompt", default="cube", help="Object prompt")
    args = parser.parse_args()

    client = SegmentationClient(server_url=args.server)

    print(f"Checking server at {args.server}...")
    if not client.health_check():
        print("ERROR: Server not ready")
        return 1
    print("Server ready")

    rgb = cv2.imread(args.image, cv2.IMREAD_UNCHANGED)
    if rgb is None:
        print(f"ERROR: Could not load image: {args.image}")
        return 1

    depth = cv2.imread(args.depth, cv2.IMREAD_ANYDEPTH)
    if depth is None:
        print(f"ERROR: Could not load depth: {args.depth}")
        return 1

    if depth.dtype == np.uint16:
        depth = depth.astype(np.float32) / 1000.0
    elif depth.dtype != np.float32:
        depth = depth.astype(np.float32)

    print(f"Loaded RGB: {rgb.shape}, Depth: {depth.shape} ({depth.dtype})")
    success, pointcloud, message = client.detect_object(args.prompt, rgb, depth)

    if not success:
        print(f"FAILURE: {message}")
        return 1

    assert pointcloud is not None
    print(f"SUCCESS: {message}")
    print(f"Point cloud shape: {pointcloud.shape}")
    print(f"X: [{pointcloud[:, 0].min():.3f}, {pointcloud[:, 0].max():.3f}]")
    print(f"Y: [{pointcloud[:, 1].min():.3f}, {pointcloud[:, 1].max():.3f}]")
    print(f"Z: [{pointcloud[:, 2].min():.3f}, {pointcloud[:, 2].max():.3f}]")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
