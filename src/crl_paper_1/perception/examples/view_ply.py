import open3d as o3d
import sys
import numpy as np

if len(sys.argv) < 2:
    print("Usage: python view_ply.py <ply_file>")
    sys.exit(1)

ply_file = sys.argv[1]

# Load the point cloud
pcd = o3d.io.read_point_cloud(ply_file)

# Visualize the point cloud
o3d.visualization.draw_geometries([pcd])

# Compute the axis-aligned and oriented bounding boxes
bb = pcd.get_axis_aligned_bounding_box()
bb.color = (1, 0, 0)
obb = pcd.get_oriented_bounding_box()
obb.color = (0, 1, 0)
mobb = pcd.get_minimal_oriented_bounding_box()
mobb.color = (0, 0, 1)
o3d.visualization.draw_geometries([pcd, bb, obb, mobb])

# estimate normals
pcd.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
o3d.visualization.draw_geometries([pcd],
                                  point_show_normal=True)
print("Print a normal vector of the 0th point")
print(pcd.normals[0])
print("Print the normal vectors of the first 10 points")
print(np.asarray(pcd.normals)[:10, :])

# Plane Segmentation
plane_model, inliers = pcd.segment_plane(distance_threshold=0.001,
                                         ransac_n=3,
                                         num_iterations=5000)
[a, b, c, d] = plane_model
print(f"Plane equation: {a:.2f}x + {b:.2f}y + {c:.2f}z + {d:.2f} = 0")

inlier_cloud = pcd.select_by_index(inliers)
inlier_cloud.paint_uniform_color([1.0, 0, 0])
outlier_cloud = pcd.select_by_index(inliers, invert=True)
outlier_cloud.paint_uniform_color([0, 1.0, 0])
o3d.visualization.draw_geometries([inlier_cloud, outlier_cloud])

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

plane_mesh = plane_mesh_from_model(plane_model, inlier_cloud, size=0.02, thickness=None)
plane_mesh.paint_uniform_color([0, 0, 1])

o3d.visualization.draw_geometries([outlier_cloud, inlier_cloud, plane_mesh])



# Planer Patch Detection
oboxes = pcd.detect_planar_patches(
    normal_variance_threshold_deg=60,
    coplanarity_deg=75,
    outlier_ratio=0.75,
    min_plane_edge_length=0,
    min_num_points=0,
    search_param=o3d.geometry.KDTreeSearchParamKNN(knn=30))

print("Detected {} patches".format(len(oboxes)))

geometries = []
for obox in oboxes:
    mesh = o3d.geometry.TriangleMesh.create_from_oriented_bounding_box(obox, scale=[1, 1, 0.0001])
    mesh.paint_uniform_color(obox.color)
    geometries.append(mesh)
    geometries.append(obox)
geometries.append(pcd)

o3d.visualization.draw_geometries(geometries)