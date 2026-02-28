import open3d as o3d
import sys
import numpy as np
from abc import ABC, abstractmethod
import argparse

"""
This is a test script for cube strategies. Given a point cloud of mostly cube points,
we want to find the cube pose. 

Usage:
    python view_cube_from_ply.py <ply_file>
"""

# =============================================
# Cube Strategies
# =============================================

class Cube:
    """Will probably be replaced with a pose stamped message or something later, but for now just a numpy array."""
    def __init__(self, pose: np.ndarray, cube_size: float):
        self.pose = pose  # 4x4 numpy array
        self.cube_size = cube_size
    def get_center(self):
        return self.pose[:3, 3]
    def get_rotation(self):
        return self.pose[:3, :3]
    def get_corners(self):
        # Returns the 8 corners of the cube in world coordinates
        half_size = self.cube_size / 2
        local_corners = np.array([
            [-half_size, -half_size, -half_size],
            [-half_size, -half_size,  half_size],
            [-half_size,  half_size, -half_size],
            [-half_size,  half_size,  half_size],
            [ half_size, -half_size, -half_size],
            [ half_size, -half_size,  half_size],
            [ half_size,  half_size, -half_size],
            [ half_size,  half_size,  half_size],
        ])  # (8,3)
        world_corners = (self.pose[:3,:3] @ local_corners.T).T + self.pose[:3,3]
        return world_corners
    def transform(self, transform: np.ndarray) -> 'Cube':
        """Apply a transformation to the cube and return a new Cube."""
        new_pose = transform @ self.pose
        return self.__class__(new_pose, self.cube_size)

class CubeStrategyBaseClass(ABC):
    
    def __init__(self, pcd, cube_size: float):
        self.pcd = pcd
        self.cube_size = cube_size

    @abstractmethod
    def find_cube(self, view_steps: bool = False) -> Cube:
        pass

class CubeFromFirstPlaneStrategy(CubeStrategyBaseClass):
    """
    A simple strategy that just finds the first plane in the point cloud and assumes it's one of the sides of the cube. 
    This is obviously not very robust, but it's a starting point.
    """

    def __init__(self, pcd, cube_size):
        super().__init__(pcd, cube_size)

    def find_cube_pose(self, view_steps: bool = False) -> np.ndarray:
        # Find First plane
        plane_model, inliers = self.pcd.segment_plane(distance_threshold=0.001,
                                                      ransac_n=3,
                                                      num_iterations=5000)
        if view_steps:
            # Print plane equation
            a, b, c, d = plane_model
            print(f"Plane equation: {a:.2f}x + {b:.2f}y + {c:.2f}z + {d:.2f} = 0")
            # Visualize plane inliers and outliers
            inlier_cloud = self.pcd.select_by_index(inliers)
            inlier_cloud.paint_uniform_color([1.0, 0, 0])
            outlier_cloud = self.pcd.select_by_index(inliers, invert=True)
            outlier_cloud.paint_uniform_color([0, 1.0, 0])
            o3d.visualization.draw_geometries([inlier_cloud, outlier_cloud])

        # Find center of plane
        inlier_cloud = self.pcd.select_by_index(inliers)
        center = inlier_cloud.get_center()

        if view_steps:
            print(f"Plane center: {center}")

            # Create colored point to show center
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.005)
            sphere.translate(center)
            sphere.paint_uniform_color([0, 0, 1])

            # Create square mesh to show plane
            plane_mesh = plane_mesh_from_model(plane_model, inlier_cloud, size=0.02, thickness=None)
            plane_mesh.paint_uniform_color([1, 1, 0])

            # Visualize point cloud with center point
            o3d.visualization.draw_geometries([self.pcd, sphere, plane_mesh])

        # Offset the center by half the cube size in the direction of the plane normal to get the cube center
        normal = np.array(plane_model[:3])
        normal /= np.linalg.norm(normal)
        cube_center = center + normal * (self.cube_size / 2)

        # Construct a pose for the cube. For simplicity, we'll just use the plane normal as the z-axis of the cube and pick arbitrary x and y axes.
        z_axis = normal
        x_axis = np.array([1, 0, 0])
        if abs(np.dot(x_axis, z_axis)) > 0.9:
            print("Adjusting x_axis to avoid parallelism with z_axis")
            x_axis = np.array([0, 1, 0])
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= np.linalg.norm(y_axis)
        x_axis = np.cross(y_axis, z_axis)
        x_axis /= np.linalg.norm(x_axis)
        pose = np.eye(4)
        pose[:3, 0] = x_axis
        pose[:3, 1] = y_axis
        pose[:3, 2] = z_axis
        pose[:3, 3] = cube_center
        return pose
    
    def find_cube(self, view_steps = False):
        return Cube(self.find_cube_pose(view_steps), self.cube_size)

# =============================================
# View PLY
# =============================================

class CubeViewer:
    """
    Views the pointcloud with a box drawn around the cube. This is just for visualization and debugging.
    """
    def __init__(self, pcd, cube: Cube):
        self.pcd = pcd
        self.cube = cube

    def create_box_mesh(self, center, rotation, size, color=[0.7, 0.1, 0.1]):
        """
        Create a solid box (TriangleMesh)

        Args:
            center: (3,) xyz
            rotation: (3,3) rotation matrix
            size: (3,) dx, dy, dz
        """
        dx, dy, dz = size

        # Create box at origin
        mesh = o3d.geometry.TriangleMesh.create_box(dx, dy, dz)

        # Move origin from corner -> center
        mesh.translate(-np.array([dx/2, dy/2, dz/2]))

        # Apply rotation
        mesh.rotate(rotation, center=(0, 0, 0))

        # Move to final position
        mesh.translate(center)

        # Optional: color
        mesh.paint_uniform_color(color)

        return mesh
    
    def create_box_lineset(self, center, rotation, size, color=[0, 1, 0]):
        """
        Create a wireframe box using LineSet
        """
        # Create oriented bounding box
        obb = o3d.geometry.OrientedBoundingBox(center, rotation, size)

        # Convert to LineSet (12 edges)
        line_set = o3d.geometry.LineSet.create_from_oriented_bounding_box(obb)

        # Color lines
        line_set.paint_uniform_color(color)

        return line_set
    
    def create_cube_mesh(self):
        # Create a mesh box for the cube
        center = self.cube.get_center()
        rotation = self.cube.get_rotation()
        size = [self.cube.cube_size]*3
        color = [0.7, 0.1, 0.1]
        return self.create_box_mesh(center, rotation, size, color)
        
    def create_cube_outline(self):
        # Create a wireframe box for the cube
        center = self.cube.get_center()
        rotation = self.cube.get_rotation()
        size = [self.cube.cube_size]*3
        color = [0, 1, 0]
        return self.create_box_lineset(center, rotation, size, color)

    def visualize_pcd_with_mesh(self):
        cube_mesh = self.create_cube_mesh()
        o3d.visualization.draw_geometries([self.pcd, cube_mesh])

    def visualize_pcd_with_outline(self):
        cube_outline = self.create_cube_outline()
        o3d.visualization.draw_geometries([self.pcd, cube_outline])

    def visualize_cube_on_other_pcd(self, other_pcd):
        cube_mesh = self.create_cube_mesh()
        o3d.visualization.draw_geometries([other_pcd, cube_mesh])

def plane_mesh_from_model(plane_model, inlier_cloud, size=0.02, thickness=None):
    """
    plane_model: [a,b,c,d] from segment_plane
    inlier_cloud: o3d.geometry.PointCloud (used to choose a good point on plane)
    size: half-extent of the rendered square (meters-ish)
    thickness: if not None, extrude into a very thin box (optional)
    """
    a, b, c, d = plane_model
    n = np.array([a, b, c], dtype=float)
    n /= np.linalg.norm(n)

    pts = np.asarray(inlier_cloud.points)
    p0 = pts.mean(axis=0)  # point on plane region

    # pick a vector not parallel to n
    v = np.array([1.0, 0.0, 0.0])
    if abs(np.dot(v, n)) > 0.9:
        v = np.array([0.0, 1.0, 0.0])

    t1 = np.cross(n, v); t1 /= np.linalg.norm(t1)  # in-plane axis 1
    t2 = np.cross(n, t1); t2 /= np.linalg.norm(t2) # in-plane axis 2

    corners = np.array([
        p0 + size*t1 + size*t2,
        p0 + size*t1 - size*t2,
        p0 - size*t1 + size*t2,
        p0 - size*t1 - size*t2,
    ])

    if thickness is None:
        # Two triangles rectangle
        vertices = corners
        faces = np.array([[0, 1, 2], [1, 3, 2]], dtype=np.int32)

        mesh = o3d.geometry.TriangleMesh()
        mesh.vertices = o3d.utility.Vector3dVector(vertices)
        mesh.triangles = o3d.utility.Vector3iVector(faces)
        mesh.compute_vertex_normals()
        return mesh
    else:
        # Optional: extrude a thin box along normal for visibility
        top = corners + 0.5*thickness*n
        bot = corners - 0.5*thickness*n
        vertices = np.vstack([top, bot])
        faces = np.array([
            [0,1,2],[1,3,2],      # top
            [4,6,5],[5,6,7],      # bottom
            [0,2,4],[2,6,4],      # side
            [1,5,3],[3,5,7],      # side
            [0,4,1],[1,4,5],      # side
            [2,3,6],[3,7,6],      # side
        ], dtype=np.int32)

        mesh = o3d.geometry.TriangleMesh()
        mesh.vertices = o3d.utility.Vector3dVector(vertices)
        mesh.triangles = o3d.utility.Vector3iVector(faces)
        mesh.compute_vertex_normals()
        return mesh

# =============================================
# Main
# =============================================

def argparse_args():
    parser = argparse.ArgumentParser(description="View Cube from PLY")
    parser.add_argument("ply_file", type=str, help="Path to the PLY file to view")
    parser.add_argument("--cube_size", type=float, default=0.04, help="Size of the cube")
    parser.add_argument("--scene_ply_path", type=str, default=None, help="Optional path to a second PLY file to visualize the cube on top of")
    return parser.parse_args()

def get_pcd_from_ply(ply_file):
    # Load the point cloud
    pcd = o3d.io.read_point_cloud(ply_file)
    return pcd

def main():
    args = argparse_args()
    ply_file = args.ply_file
    cube_size = args.cube_size
    scene_ply_path = args.scene_ply_path

    # Load the point cloud
    pcd = get_pcd_from_ply(ply_file)

    # Visualize the point cloud
    o3d.visualization.draw_geometries([pcd])

    # Find the cube using the strategy
    strategy = CubeFromFirstPlaneStrategy(pcd, cube_size)
    cube = strategy.find_cube(view_steps=True)

    # Visualize the cube with the point cloud
    cube_viewer = CubeViewer(pcd, cube)
    cube_viewer.visualize_pcd_with_mesh()
    cube_viewer.visualize_pcd_with_outline()

    # Optionally visualize the cube on a different point cloud
    if scene_ply_path is not None:
        other_pcd = get_pcd_from_ply(scene_ply_path)
        cube_viewer.visualize_cube_on_other_pcd(other_pcd)


if __name__ == "__main__":
    main()