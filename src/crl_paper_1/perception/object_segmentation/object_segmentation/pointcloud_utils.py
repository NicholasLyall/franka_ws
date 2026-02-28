"""Depth-to-pointcloud conversion utilities."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class CameraIntrinsics:
    """Pinhole camera intrinsics."""

    fx: float
    fy: float
    cx: float
    cy: float


def depth_to_pointcloud(
    depth_image: np.ndarray,
    mask: np.ndarray,
    camera_intrinsics: CameraIntrinsics,
) -> np.ndarray:
    """Convert a masked depth image (meters) to an Nx3 point cloud."""
    if depth_image.ndim != 2:
        raise ValueError(f"Depth image must be 2D, got shape {depth_image.shape}")
    if mask.ndim != 2:
        raise ValueError(f"Mask must be 2D, got shape {mask.shape}")
    if depth_image.shape != mask.shape:
        raise ValueError(
            f"Depth/mask shape mismatch: depth={depth_image.shape}, mask={mask.shape}"
        )
    if depth_image.dtype != np.float32:
        raise ValueError(f"Depth image must be float32 meters, got {depth_image.dtype}")

    fx = float(camera_intrinsics.fx)
    fy = float(camera_intrinsics.fy)
    cx = float(camera_intrinsics.cx)
    cy = float(camera_intrinsics.cy)

    if fx <= 0.0 or fy <= 0.0:
        raise ValueError("Invalid depth data: camera intrinsics fx/fy must be > 0")

    has_any_valid_depth = np.any(np.isfinite(depth_image) & (depth_image > 0.0))
    if not has_any_valid_depth:
        raise ValueError("Invalid depth data: no finite positive depth values")

    mask_bool = mask.astype(bool)
    v_all, u_all = np.nonzero(mask_bool)
    if u_all.size == 0:
        return np.zeros((0, 3), dtype=np.float32)

    z_all = depth_image[v_all, u_all]
    valid = np.isfinite(z_all) & (z_all > 0.0) & (z_all <= 5.0)
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float32)

    u = u_all[valid].astype(np.float32)
    v = v_all[valid].astype(np.float32)
    z = z_all[valid].astype(np.float32)

    x = (u - cx) * z / fx
    y = (v - cy) * z / fy

    return np.stack([x, y, z], axis=1).astype(np.float32)
