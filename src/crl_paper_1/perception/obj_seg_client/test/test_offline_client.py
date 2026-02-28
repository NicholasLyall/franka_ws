"""Offline manual test that calls server and saves returned pointcloud as PLY."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from obj_seg_client import SegmentationClient


def save_pointcloud_ply(points: np.ndarray, filepath: str) -> None:
    """Save Nx3 pointcloud in ASCII PLY format."""
    header = f"""ply
format ascii 1.0
element vertex {len(points)}
property float x
property float y
property float z
end_header
"""
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(header)
        for point in points:
            f.write(f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline client test")
    parser.add_argument("--rgb", required=True, help="Path to RGB image")
    parser.add_argument("--depth", required=True, help="Path to depth image")
    parser.add_argument("--prompt", required=True, help="Prompt, e.g. 'red cube'")
    parser.add_argument("--server", default="http://localhost:5000", help="Server URL")
    parser.add_argument("--output", default="result.ply", help="Output PLY path")
    args = parser.parse_args()

    client = SegmentationClient(server_url=args.server)
    if not client.health_check():
        print("ERROR: Server not ready or unreachable")
        return 1

    rgb = cv2.imread(args.rgb, cv2.IMREAD_UNCHANGED)
    if rgb is None:
        print(f"ERROR: Could not load RGB image from {args.rgb}")
        return 1

    depth = cv2.imread(args.depth, cv2.IMREAD_ANYDEPTH)
    if depth is None:
        print(f"ERROR: Could not load depth image from {args.depth}")
        return 1

    if depth.dtype == np.uint16:
        print("Converting depth uint16 (mm) -> float32 (m)")
        depth = depth.astype(np.float32) / 1000.0
    elif depth.dtype != np.float32:
        print(f"Converting depth {depth.dtype} -> float32 (assuming meters)")
        depth = depth.astype(np.float32)

    success, pointcloud, message = client.detect_object(args.prompt, rgb, depth)
    if not success:
        print(f"FAILURE: {message}")
        return 1

    assert pointcloud is not None
    print(f"SUCCESS: {message}")
    print(f"Pointcloud size: {pointcloud.shape}")
    save_pointcloud_ply(pointcloud, args.output)
    print(f"Saved pointcloud: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
