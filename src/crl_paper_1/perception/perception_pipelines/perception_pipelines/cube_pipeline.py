"""Pure Python cube-finding pipeline utilities."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Optional, Tuple

import numpy as np
import open3d as o3d


class Cube:
    """Cube pose container (4x4 pose matrix + side length)."""

    def __init__(self, pose: np.ndarray, cube_size: float):
        self.pose = pose
        self.cube_size = float(cube_size)

    def get_center(self) -> np.ndarray:
        """Return cube center in world coordinates."""
        return self.pose[:3, 3]

    def get_rotation(self) -> np.ndarray:
        """Return 3x3 cube rotation matrix."""
        return self.pose[:3, :3]

    def get_corners(self) -> np.ndarray:
        """Return the 8 cube corners in world coordinates."""
        half_size = self.cube_size / 2.0
        local_corners = np.array(
            [
                [-half_size, -half_size, -half_size],
                [-half_size, -half_size, half_size],
                [-half_size, half_size, -half_size],
                [-half_size, half_size, half_size],
                [half_size, -half_size, -half_size],
                [half_size, -half_size, half_size],
                [half_size, half_size, -half_size],
                [half_size, half_size, half_size],
            ],
            dtype=np.float64,
        )
        return (self.pose[:3, :3] @ local_corners.T).T + self.pose[:3, 3]

    def transform(self, transform: np.ndarray) -> "Cube":
        """Apply a transform and return a new cube."""
        return Cube(transform @ self.pose, self.cube_size)


class CubeStrategyBaseClass(ABC):
    """Abstract strategy for estimating cube pose from pointcloud points."""

    def __init__(self, cube_size: float):
        self.cube_size = float(cube_size)

    @abstractmethod
    def find_cube(self, points: np.ndarray) -> Optional[Cube]:
        """Estimate a cube pose from a pointcloud array."""


class CubeFromFirstPlaneStrategy(CubeStrategyBaseClass):
    """Infer cube pose by fitting first dominant plane and offsetting by half cube size."""

    def __init__(
        self,
        cube_size: float,
        distance_threshold: float = 0.001,
        ransac_n: int = 3,
        num_iterations: int = 5000,
    ):
        super().__init__(cube_size)
        self.distance_threshold = float(distance_threshold)
        self.ransac_n = int(ransac_n)
        self.num_iterations = int(num_iterations)

    def find_cube(self, points: np.ndarray) -> Optional[Cube]:
        """Estimate cube pose from Nx3 pointcloud array."""
        if points.shape[0] < max(self.ransac_n, 3):
            return None

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64, copy=False))

        plane_model, inliers = pcd.segment_plane(
            distance_threshold=self.distance_threshold,
            ransac_n=self.ransac_n,
            num_iterations=self.num_iterations,
        )

        if inliers is None or len(inliers) == 0:
            return None

        inlier_cloud = pcd.select_by_index(inliers)
        center = np.asarray(inlier_cloud.get_center(), dtype=np.float64)

        normal = np.array(plane_model[:3], dtype=np.float64)
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm < 1e-12:
            return None
        normal /= normal_norm

        cube_center = center + normal * (self.cube_size / 2.0)

        z_axis = normal
        x_axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(x_axis, z_axis))) > 0.9:
            x_axis = np.array([0.0, 1.0, 0.0], dtype=np.float64)

        y_axis = np.cross(z_axis, x_axis)
        y_norm = float(np.linalg.norm(y_axis))
        if y_norm < 1e-12:
            return None
        y_axis /= y_norm

        x_axis = np.cross(y_axis, z_axis)
        x_norm = float(np.linalg.norm(x_axis))
        if x_norm < 1e-12:
            return None
        x_axis /= x_norm

        pose = np.eye(4, dtype=np.float64)
        pose[:3, 0] = x_axis
        pose[:3, 1] = y_axis
        pose[:3, 2] = z_axis
        pose[:3, 3] = cube_center

        return Cube(pose=pose, cube_size=self.cube_size)


class CubePipeline:
    """Thin wrapper providing a consistent run() API for cube detection."""

    def __init__(self, strategy: CubeStrategyBaseClass):
        self.strategy = strategy

    def run(self, points: np.ndarray) -> Tuple[bool, Optional[Cube], str]:
        """Run cube detection on pointcloud points."""
        if not isinstance(points, np.ndarray):
            return False, None, "Invalid pointcloud: expected numpy.ndarray"
        if points.ndim != 2 or points.shape[1] != 3:
            return False, None, f"Invalid pointcloud shape: expected (N, 3), got {points.shape}"
        if points.shape[0] == 0:
            return False, None, "Invalid pointcloud: empty point set"
        if points.dtype != np.float32:
            return False, None, f"Invalid pointcloud dtype: expected float32, got {points.dtype}"

        try:
            cube = self.strategy.find_cube(points)
        except Exception as exc:  # noqa: BLE001
            return False, None, f"Cube strategy error: {exc}"

        if cube is None:
            return False, None, "No cube found in pointcloud"

        return True, cube, "Cube found"
