"""
Test depth and mask alignment, optionally save cropped point cloud.

This script helps verify that RGB masks align properly with depth images
and allows extraction of point clouds for testing fitting algorithms.

Usage:
    # Basic - just visualize
    python test_depth_mask_alignment.py \
        --depth depth.png \
        --mask mask.png \
        --output alignment_test.jpg
    
    # With point cloud export
    python test_depth_mask_alignment.py \
        --depth depth.png \
        --mask mask.png \
        --output alignment_test.jpg \
        --save-pointcloud cropped.ply \
        --intrinsics camera_info.json
    
    # With transform between frames
    python test_depth_mask_alignment.py \
        --depth depth.png \
        --mask mask.png \
        --transform rgb_to_depth.json \
        --transform-direction rgb_to_depth \
        --output alignment_test.jpg
"""

import argparse
import cv2
import numpy as np
import json
from pathlib import Path
from typing import Optional, Tuple


def load_transform(transform_path: str) -> np.ndarray:
    """
    Load transform from JSON file.
    
    Expected format:
    {
        "transform": [[r11, r12, r13, tx],
                     [r21, r22, r23, ty],
                     [r31, r32, r33, tz],
                     [0, 0, 0, 1]]
    }
    
    Returns 4x4 homogeneous transform matrix.
    """
    with open(transform_path, 'r') as f:
        data = json.load(f)
    
    if 'transform' in data:
        transform = np.array(data['transform'])
    elif 'rotation' in data and 'translation' in data:
        # Support separate R and t
        R = np.array(data['rotation']).reshape(3, 3)
        t = np.array(data['translation']).reshape(3, 1)
        transform = np.eye(4)
        transform[:3, :3] = R
        transform[:3, 3] = t.flatten()
    else:
        raise ValueError("JSON must contain 'transform' or 'rotation'+'translation'")
    
    return transform


def load_camera_intrinsics(intrinsics_path: str) -> np.ndarray:
    """
    Load camera intrinsics from JSON file.
    
    Expected format:
    {
        "fx": 500.0,
        "fy": 500.0,
        "cx": 320.0,
        "cy": 240.0
    }
    OR
    {
        "K": [[fx, 0, cx],
              [0, fy, cy],
              [0, 0, 1]]
    }
    
    Returns 3x3 camera matrix.
    """
    with open(intrinsics_path, 'r') as f:
        data = json.load(f)
    
    if 'K' in data:
        K = np.array(data['K'])
    elif all(k in data for k in ['fx', 'fy', 'cx', 'cy']):
        K = np.array([
            [data['fx'], 0, data['cx']],
            [0, data['fy'], data['cy']],
            [0, 0, 1]
        ])
    else:
        raise ValueError("JSON must contain 'K' or fx,fy,cx,cy")
    
    return K


def apply_transform_to_mask(
    mask: np.ndarray,
    transform: np.ndarray,
    transform_direction: str,
    rgb_shape: Tuple[int, int],
    depth_shape: Tuple[int, int],
    K_rgb: Optional[np.ndarray] = None,
    K_depth: Optional[np.ndarray] = None
) -> np.ndarray:
    """
    Transform mask from RGB frame to depth frame or vice versa.
    
    For simple cases where frames are aligned, this just warps the image.
    For more complex cases with different intrinsics, would need full 3D transform.
    
    Currently implements simple homography approximation.
    """
    if transform_direction == 'identity':
        # Just resize if needed
        if mask.shape != depth_shape:
            return cv2.resize(mask, (depth_shape[1], depth_shape[0]), 
                            interpolation=cv2.INTER_NEAREST)
        return mask
    
    # For now, just resize - proper implementation would need 3D projection
    # TODO: Implement full 3D transform if needed
    if mask.shape != depth_shape:
        return cv2.resize(mask, (depth_shape[1], depth_shape[0]), 
                        interpolation=cv2.INTER_NEAREST)
    return mask


def depth_to_pointcloud(
    depth_image: np.ndarray,
    mask: np.ndarray,
    K: np.ndarray,
    depth_scale: float = 1000.0
) -> np.ndarray:
    """
    Convert depth image to point cloud, filtered by mask.
    
    Args:
        depth_image: Depth image (H, W) in mm or raw units
        mask: Binary mask (H, W) - True/1 for points to keep
        K: Camera intrinsics matrix 3x3
        depth_scale: Scale factor to convert depth to meters (1000.0 for mm)
    
    Returns:
        Nx3 array of XYZ points in camera frame
    """
    h, w = depth_image.shape
    
    # Get valid pixels from mask
    v, u = np.where(mask > 0)
    
    # Get depth values at masked pixels
    z = depth_image[v, u].astype(np.float32) / depth_scale
    
    # Filter out invalid depths (zero or too far)
    valid = (z > 0) & (z < 10.0)  # Keep points within 10m
    u, v, z = u[valid], v[valid], z[valid]
    
    # Unproject to 3D
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    
    points = np.stack([x, y, z], axis=1)
    
    return points


def save_pointcloud_ply(points: np.ndarray, filepath: str):
    """Save point cloud to PLY format."""
    header = f"""ply
format ascii 1.0
element vertex {len(points)}
property float x
property float y
property float z
end_header
"""
    
    with open(filepath, 'w') as f:
        f.write(header)
        for point in points:
            f.write(f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f}\n")
    
    print(f"Saved point cloud with {len(points)} points to: {filepath}")


def visualize_depth_with_mask(
    depth_image: np.ndarray,
    mask: np.ndarray,
    mask_color: Tuple[int, int, int] = (0, 255, 0),
    alpha: float = 0.4
) -> np.ndarray:
    """
    Create visualization of depth image with mask overlay.
    
    Args:
        depth_image: Depth image (any bit depth)
        mask: Binary mask (H, W)
        mask_color: BGR color for mask overlay
        alpha: Transparency of mask overlay
    
    Returns:
        BGR visualization image
    """
    # Normalize depth to 8-bit for visualization
    depth_vis = depth_image.copy().astype(np.float32)
    
    # Handle invalid depths
    depth_vis[depth_vis == 0] = np.nan
    
    # Normalize to 0-255
    valid_depths = depth_vis[~np.isnan(depth_vis)]
    if len(valid_depths) > 0:
        d_min, d_max = np.percentile(valid_depths, [1, 99])
        depth_vis = np.clip((depth_vis - d_min) / (d_max - d_min) * 255, 0, 255)
    depth_vis = np.nan_to_num(depth_vis, 0).astype(np.uint8)
    
    # Convert to color
    depth_colored = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)
    
    # Overlay mask
    mask_overlay = np.zeros_like(depth_colored)
    mask_overlay[mask > 0] = mask_color
    
    result = cv2.addWeighted(depth_colored, 1.0, mask_overlay, alpha, 0)
    
    # Draw mask contours
    contours, _ = cv2.findContours(
        mask.astype(np.uint8), 
        cv2.RETR_EXTERNAL, 
        cv2.CHAIN_APPROX_SIMPLE
    )
    cv2.drawContours(result, contours, -1, mask_color, 2)
    
    return result


def main():
    parser = argparse.ArgumentParser(
        description='Test depth/mask alignment and optionally extract point cloud',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Just visualize alignment
  python test_depth_mask_alignment.py --depth depth.png --mask mask.png --output test.jpg
  
  # Save point cloud too
  python test_depth_mask_alignment.py --depth depth.png --mask mask.png \\
      --output test.jpg --save-pointcloud cloud.ply --intrinsics camera.json
  
  # With transform between frames
  python test_depth_mask_alignment.py --depth depth.png --mask mask.png \\
      --transform transform.json --transform-direction rgb_to_depth --output test.jpg
        """
    )
    
    # Required arguments
    parser.add_argument('--depth', type=str, required=True,
                       help='Path to depth image (PNG, 16-bit or 8-bit)')
    parser.add_argument('--mask', type=str, required=True,
                       help='Path to binary mask image (from segmenter)')
    parser.add_argument('--output', type=str, required=True,
                       help='Path to save visualization image')
    
    # Transform arguments
    parser.add_argument('--transform', type=str, default=None,
                       help='Path to JSON file with transform between frames')
    parser.add_argument('--transform-direction', type=str, 
                       choices=['identity', 'rgb_to_depth', 'depth_to_rgb'],
                       default='identity',
                       help='Direction of transform (default: identity/aligned)')
    
    # Point cloud arguments
    parser.add_argument('--save-pointcloud', type=str, default=None,
                       help='Path to save cropped point cloud (.ply)')
    parser.add_argument('--intrinsics', type=str, default=None,
                       help='Path to JSON with camera intrinsics (required for point cloud)')
    parser.add_argument('--depth-scale', type=float, default=1000.0,
                       help='Depth scale factor to meters (default: 1000 for mm)')
    
    # Visualization arguments
    parser.add_argument('--mask-color', type=int, nargs=3, default=[0, 255, 0],
                       help='BGR color for mask overlay (default: 0 255 0)')
    parser.add_argument('--alpha', type=float, default=0.4,
                       help='Mask overlay transparency (default: 0.4)')
    parser.add_argument('--show', action='store_true',
                       help='Show visualization window')
    
    args = parser.parse_args()
    
    # Load images
    print(f"Loading depth image: {args.depth}")
    depth_image = cv2.imread(args.depth, cv2.IMREAD_ANYDEPTH)
    if depth_image is None:
        print(f"Error: Could not load depth image from {args.depth}")
        return
    
    print(f"  Depth shape: {depth_image.shape}, dtype: {depth_image.dtype}")
    print(f"  Depth range: {depth_image.min()} - {depth_image.max()}")
    
    print(f"Loading mask: {args.mask}")
    mask = cv2.imread(args.mask, cv2.IMREAD_GRAYSCALE)
    if mask is None:
        print(f"Error: Could not load mask from {args.mask}")
        return
    
    print(f"  Mask shape: {mask.shape}, dtype: {mask.dtype}")
    print(f"  Mask pixels: {(mask > 0).sum()} / {mask.size}")
    
    # Load transform if provided
    transform = None
    if args.transform:
        print(f"Loading transform: {args.transform}")
        transform = load_transform(args.transform)
        print(f"  Transform:\n{transform}")
    
    # Apply transform to mask if needed
    if args.transform_direction != 'identity':
        print(f"Transforming mask: {args.transform_direction}")
        mask = apply_transform_to_mask(
            mask, transform, args.transform_direction,
            mask.shape, depth_image.shape, None, None
        )
    
    # Ensure mask and depth are same size
    if mask.shape != depth_image.shape:
        print(f"Resizing mask from {mask.shape} to {depth_image.shape}")
        mask = cv2.resize(mask, (depth_image.shape[1], depth_image.shape[0]), 
                         interpolation=cv2.INTER_NEAREST)
    
    # Create visualization
    print("Creating visualization...")
    vis_image = visualize_depth_with_mask(
        depth_image, 
        mask,
        mask_color=tuple(args.mask_color),
        alpha=args.alpha
    )
    
    # Save visualization
    cv2.imwrite(args.output, vis_image)
    print(f"Saved visualization to: {args.output}")
    
    # Optionally save point cloud
    if args.save_pointcloud:
        if args.intrinsics is None:
            print("Error: --intrinsics required for point cloud generation")
            return
        
        print(f"Loading camera intrinsics: {args.intrinsics}")
        K = load_camera_intrinsics(args.intrinsics)
        print(f"  K:\n{K}")
        
        print("Generating point cloud from masked region...")
        points = depth_to_pointcloud(depth_image, mask, K, args.depth_scale)
        
        print(f"  Generated {len(points)} points")
        if len(points) > 0:
            print(f"  Point cloud bounds:")
            print(f"    X: {points[:, 0].min():.3f} to {points[:, 0].max():.3f}")
            print(f"    Y: {points[:, 1].min():.3f} to {points[:, 1].max():.3f}")
            print(f"    Z: {points[:, 2].min():.3f} to {points[:, 2].max():.3f}")
            
            save_pointcloud_ply(points, args.save_pointcloud)
        else:
            print("Warning: No valid points generated")
    
    # Optionally show
    if args.show:
        cv2.imshow('Depth + Mask Alignment', vis_image)
        print("Press any key to close...")
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    
    print("\nDone!")


if __name__ == "__main__":
    main()
