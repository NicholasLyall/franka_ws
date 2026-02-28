"""
Offline test script for CubeSegmenter.

This script allows you to test the segmentation pipeline without ROS,
using images extracted from bags or camera captures.

Usage:
    python test_segmenter_offline.py --image path/to/image.jpg --prompt "green cube"
    
You can extract images from ROS bags using:
    ros2 bag play your_bag.db3
    # In another terminal:
    ros2 run image_view extract_images image:=/k4a/rgb/image_raw
"""

import argparse
import cv2
import numpy as np
from pathlib import Path
import sys

# Add parent directory to path to import cube_segmenter
sys.path.insert(0, str(Path(__file__).parent))

from cube_segmenter import CubeSegmenter


def main():
    parser = argparse.ArgumentParser(description='Test CubeSegmenter offline')
    parser.add_argument('--image', type=str, required=True,
                       help='Path to input image')
    parser.add_argument('--prompt', type=str, default='cube',
                       help='Text prompt for detection (e.g., "green cube")')
    parser.add_argument('--confidence', type=float, default=0.3,
                       help='Confidence threshold (0.0 - 1.0)')
    parser.add_argument('--device', type=str, default='cuda',
                       help='Device to run on (cuda or cpu)')
    parser.add_argument('--save', type=str, default=None,
                       help='Path to save output visualization')
    parser.add_argument('--no-display', action='store_true',
                       help='Do not show visualization window')
    
    args = parser.parse_args()
    
    # Load image
    print(f"Loading image from: {args.image}")
    image = cv2.imread(args.image)
    
    if image is None:
        print(f"ERROR: Could not load image from {args.image}")
        sys.exit(1)
    
    print(f"Image shape: {image.shape}")
    
    # Initialize segmenter
    print(f"\nInitializing CubeSegmenter on device: {args.device}")
    try:
        segmenter = CubeSegmenter(device=args.device)
    except Exception as e:
        print(f"ERROR: Failed to initialize segmenter: {e}")
        print("\nMake sure you have installed the required dependencies:")
        print("  pip install -r requirements_segmenter.txt")
        print("  pip install git+https://github.com/facebookresearch/segment-anything-2.git")
        sys.exit(1)
    
    # Run segmentation
    print(f"\nRunning segmentation with prompt: '{args.prompt}'")
    print(f"Confidence threshold: {args.confidence}")
    
    detections = segmenter.segment(
        image, 
        args.prompt,
        confidence_threshold=args.confidence
    )
    
    # Print results
    print(f"\n{'='*60}")
    print(f"RESULTS: Found {len(detections)} detection(s)")
    print(f"{'='*60}")
    
    for i, det in enumerate(detections, 1):
        print(f"\nDetection {i}:")
        print(f"  Label: {det.label}")
        print(f"  Confidence: {det.confidence:.3f}")
        print(f"  Bounding Box: {det.bbox}")
        print(f"  Mask Area: {det.area} pixels")
        print(f"  Mask Shape: {det.mask.shape}")
    
    # Create visualization
    if len(detections) > 0:
        print(f"\nGenerating visualization...")
        vis_image = segmenter.visualize_detections(
            image, 
            detections,
            alpha=0.5,
            show_boxes=True,
            show_labels=True
        )
        
        # Display
        if not args.no_display:
            cv2.imshow('Segmentation Results', vis_image)
            print("Press any key to close the window...")
            cv2.waitKey(0)
            cv2.destroyAllWindows()
        
        # Save
        if args.save:
            cv2.imwrite(args.save, vis_image)
            print(f"Saved visualization to: {args.save}")
        elif not args.no_display:
            # Auto-save if not explicitly disabled
            output_path = Path(args.image).stem + "_segmented.jpg"
            cv2.imwrite(output_path, vis_image)
            print(f"Saved visualization to: {output_path}")
        
        # Also save individual masks
        for i, det in enumerate(detections):
            mask_path = Path(args.image).stem + f"_mask_{i}.png"
            cv2.imwrite(mask_path, det.mask.astype(np.uint8) * 255)
            print(f"Saved mask {i} to: {mask_path}")
    
    else:
        print("\nNo detections found. Try:")
        print("  - Lowering the confidence threshold (--confidence 0.2)")
        print("  - Adjusting the text prompt")
        print("  - Checking if the image contains the target object")


if __name__ == "__main__":
    main()
