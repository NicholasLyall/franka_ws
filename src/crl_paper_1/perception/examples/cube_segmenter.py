"""
Cube Segmenter - Pure Python semantic segmentation using GroundingDINO + SAM2

This module provides a CubeSegmenter class that performs open-vocabulary object detection
and segmentation. It combines GroundingDINO for text-prompted detection with SAM2 for
precise mask generation.

Author: Robot Perception Team
License: MIT
"""

import numpy as np
import cv2
from PIL import Image
import torch
from torchvision import transforms as T
from dataclasses import dataclass
from typing import List, Tuple, Optional
import warnings

# Suppress some common warnings
warnings.filterwarnings('ignore', category=UserWarning)


@dataclass
class Detection:
    """
    Container for a single detection result.
    
    Attributes:
        mask: Binary mask (H, W) where True indicates object pixels
        bbox: Bounding box in format [x1, y1, x2, y2] (pixel coordinates)
        confidence: Detection confidence score from GroundingDINO [0, 1]
        label: Matched text label from the prompt
        area: Number of pixels in the mask
    """
    mask: np.ndarray
    bbox: Tuple[int, int, int, int]
    confidence: float
    label: str
    area: int


class CubeSegmenter:
    """
    Semantic segmentation pipeline using GroundingDINO + SAM2.
    
    This class handles:
    - Text-prompted object detection via GroundingDINO
    - Precise segmentation via SAM2
    - Post-processing and filtering of results
    
    Usage:
        segmenter = CubeSegmenter(device='cuda')
        detections = segmenter.segment(image, "green cube", confidence_threshold=0.3)
    """
    
    def __init__(
        self,
        groundingdino_config: Optional[str] = None,
        groundingdino_checkpoint: Optional[str] = None,
        sam2_checkpoint: Optional[str] = None,
        sam2_config: str = "sam2_hiera_b+.yaml",
        device: str = 'cuda' if torch.cuda.is_available() else 'cpu',
        box_threshold: float = 0.25,
        text_threshold: float = 0.25,
    ):
        """
        Initialize the segmentation pipeline.
        
        Args:
            groundingdino_config: Path to GroundingDINO config. If None, uses default.
            groundingdino_checkpoint: Path to GroundingDINO weights. If None, auto-downloads.
            sam2_checkpoint: Path to SAM2 weights. If None, auto-downloads.
            sam2_config: SAM2 model config (sam2_hiera_large, sam2_hiera_base, etc.)
            device: Device to run models on ('cuda' or 'cpu')
            box_threshold: Confidence threshold for GroundingDINO boxes
            text_threshold: Text matching threshold for GroundingDINO
        """
        self.device = device
        self.box_threshold = box_threshold
        self.text_threshold = text_threshold
        
        print(f"[CubeSegmenter] Initializing on device: {device}")
        
        # Load GroundingDINO
        self._load_groundingdino(groundingdino_config, groundingdino_checkpoint)
        
        # Load SAM2
        self._load_sam2(sam2_checkpoint, sam2_config)
        
        print("[CubeSegmenter] Models loaded successfully")
    
    def _load_groundingdino(
        self, 
        config_path: Optional[str], 
        checkpoint_path: Optional[str]
    ):
        """Load GroundingDINO model."""
        try:
            from groundingdino.util.inference import load_model as load_gdino_model
            import groundingdino
            from pathlib import Path
            
            # Use default paths if not provided
            if config_path is None:
                # Find the installed package's config directory
                gdino_path = Path(groundingdino.__file__).parent
                config_path = gdino_path / "config" / "GroundingDINO_SwinT_OGC.py"
                
                # Fallback to string path if file doesn't exist
                if not config_path.exists():
                    config_path = "GroundingDINO/groundingdino/config/GroundingDINO_SwinT_OGC.py"
                
                config_path = str(config_path)
            
            if checkpoint_path is None:
                checkpoint_path = "groundingdino_swint_ogc.pth"
            
            # Download checkpoint if it doesn't exist
            checkpoint_file = Path(checkpoint_path)
            if not checkpoint_file.exists():
                print(f"[CubeSegmenter] Checkpoint not found, downloading...")
                self._download_groundingdino_checkpoint(checkpoint_path)
            
            print(f"[CubeSegmenter] Loading GroundingDINO")
            print(f"  Config: {config_path}")
            print(f"  Checkpoint: {checkpoint_path}")
            
            self.groundingdino_model = load_gdino_model(config_path, checkpoint_path)
            self.groundingdino_model = self.groundingdino_model.to(self.device)
            self.groundingdino_model.eval()
            
        except ImportError as e:
            raise ImportError(
                "GroundingDINO not found. Install with:\n"
                "pip install groundingdino-py\n"
                f"{e}"
            )
        except Exception as e:
            raise RuntimeError(f"Failed to load GroundingDINO: {e}")
    
    def _download_groundingdino_checkpoint(self, save_path: str):
        """Download GroundingDINO checkpoint if not present."""
        import urllib.request
        
        url = "https://github.com/IDEA-Research/GroundingDINO/releases/download/v0.1.0-alpha/groundingdino_swint_ogc.pth"
        
        print(f"  Downloading from {url}")
        print(f"  This may take a few minutes...")
        
        try:
            urllib.request.urlretrieve(url, save_path)
            print(f"  Downloaded to {save_path}")
        except Exception as e:
            raise RuntimeError(
                f"Failed to download checkpoint: {e}\n"
                f"Please manually download from:\n{url}\n"
                f"And save to: {save_path}"
            )
    
    def _load_sam2(self, checkpoint_path: Optional[str], config: str):
        """Load SAM2 model."""
        try:
            from sam2.build_sam import build_sam2
            from sam2.sam2_image_predictor import SAM2ImagePredictor
            
            # Auto-download if no checkpoint provided
            if checkpoint_path is None:
                checkpoint_path = "sam2_hiera_base_plus.pt"
            
            print(f"[CubeSegmenter] Loading SAM2 from {checkpoint_path}")
            sam2_model = build_sam2(config, checkpoint_path, device=self.device)
            self.sam2_predictor = SAM2ImagePredictor(sam2_model)
            
        except ImportError as e:
            raise ImportError(
                "SAM2 not found. Install with:\n"
                "pip install git+https://github.com/facebookresearch/segment-anything-2.git\n"
                f"{e}"
            )
        except Exception as e:
            raise RuntimeError(f"Failed to load SAM2: {e}")
    
    def segment(
        self, 
        rgb_image: np.ndarray,
        text_prompt: str,
        confidence_threshold: Optional[float] = None,
        max_detections: int = 10,
        min_mask_area: int = 100,
    ) -> List[Detection]:
        """
        Perform semantic segmentation on an image using text prompt.
        
        Args:
            rgb_image: Input image in BGR format (OpenCV convention) - shape (H, W, 3)
            text_prompt: Text description of objects to detect (e.g., "green cube")
            confidence_threshold: Override default box threshold. If None, uses self.box_threshold
            max_detections: Maximum number of detections to return
            min_mask_area: Minimum mask area in pixels to keep
            
        Returns:
            List of Detection objects, sorted by confidence (highest first)
        """
        if confidence_threshold is None:
            confidence_threshold = self.box_threshold
        
        # Convert BGR to RGB for model input
        rgb_image_rgb = cv2.cvtColor(rgb_image, cv2.COLOR_BGR2RGB)
        
        # Step 1: Run GroundingDINO to get bounding boxes
        boxes, confidences, labels = self._run_groundingdino(
            rgb_image_rgb, 
            text_prompt,
            confidence_threshold
        )
        
        if len(boxes) == 0:
            print(f"[CubeSegmenter] No detections found for prompt: '{text_prompt}'")
            return []
        
        print(f"[CubeSegmenter] Found {len(boxes)} detections with GroundingDINO")
        
        # Step 2: Run SAM2 to get precise masks for each box
        detections = []
        self.sam2_predictor.set_image(rgb_image_rgb)
        
        for box, confidence, label in zip(boxes, confidences, labels):
            try:
                mask = self._run_sam2_on_box(box, rgb_image_rgb.shape[:2])
                
                # Post-process mask
                mask = self._post_process_mask(mask, min_area=min_mask_area)
                
                if mask is None:
                    continue  # Mask too small or invalid
                
                # Convert box from normalized [0,1] to pixel coordinates
                h, w = rgb_image.shape[:2]
                x1, y1, x2, y2 = box
                bbox_pixels = (
                    int(x1 * w),
                    int(y1 * h),
                    int(x2 * w),
                    int(y2 * h)
                )
                
                detection = Detection(
                    mask=mask,
                    bbox=bbox_pixels,
                    confidence=float(confidence),
                    label=label,
                    area=int(mask.sum())
                )
                detections.append(detection)
                
            except Exception as e:
                print(f"[CubeSegmenter] Warning: Failed to process box: {e}")
                continue
        
        # Sort by confidence and limit results
        detections.sort(key=lambda x: x.confidence, reverse=True)
        detections = detections[:max_detections]
        
        # Filter overlapping masks (keep highest confidence)
        detections = self._filter_overlapping_masks(detections, iou_threshold=0.5)
        
        print(f"[CubeSegmenter] Returning {len(detections)} final detections")
        return detections

    def _cxcywh_to_xyxy(self, boxes: np.ndarray) -> np.ndarray:
        # boxes: (N,4) in cx,cy,w,h normalized
        cx = boxes[:, 0]
        cy = boxes[:, 1]
        w  = boxes[:, 2]
        h  = boxes[:, 3]
        x1 = cx - w / 2.0
        y1 = cy - h / 2.0
        x2 = cx + w / 2.0
        y2 = cy + h / 2.0
        xyxy = np.stack([x1, y1, x2, y2], axis=1)
        # clip to [0,1]
        return np.clip(xyxy, 0.0, 1.0)

    def _run_groundingdino(
        self, 
        image_rgb: np.ndarray,
        text_prompt: str,
        box_threshold: float
    ) -> Tuple[np.ndarray, np.ndarray, List[str]]:
        """
        Run GroundingDINO detection.
        
        Returns:
            boxes: Nx4 array of normalized boxes [x1, y1, x2, y2] in range [0, 1]
            confidences: N-length array of confidence scores
            labels: List of N matched text labels
        """
        from groundingdino.util.inference import predict
        
        # Convert to PIL Image and apply standard transform
        image_pil = Image.fromarray(image_rgb)
        transform = T.Compose([
            T.ToTensor(),
            T.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225])
        ])
        image_tensor = transform(image_pil)
        
        # GroundingDINO expects PIL Image or can work with array
        # The predict function handles preprocessing internally
        boxes, confidences, phrases = predict(
            model=self.groundingdino_model,
            image=image_tensor,
            caption=text_prompt,
            box_threshold=box_threshold,
            text_threshold=self.text_threshold,
            device=self.device
        )

        # # Model takes tensor input not raw image
        # boxes, confidences, phrases = predict(
        #     model=self.groundingdino_model,
        #     image=image_rgb,   # HWC uint8 RGB
        #     caption=text_prompt,
        #     box_threshold=box_threshold,
        #     text_threshold=self.text_threshold,
        #     device=self.device
        # )

        
        # Convert to numpy if needed
        if torch.is_tensor(boxes):
            boxes = boxes.cpu().numpy()
        if torch.is_tensor(confidences):
            confidences = confidences.cpu().numpy()
        
        boxes = self._cxcywh_to_xyxy(boxes)
        return boxes, confidences, phrases
    
    def _run_sam2_on_box(
        self, 
        box: np.ndarray,
        image_shape: Tuple[int, int]
    ) -> np.ndarray:
        """
        Run SAM2 predictor on a single box.
        
        Args:
            box: Normalized box [x1, y1, x2, y2] in range [0, 1]
            image_shape: (height, width) of the image
            
        Returns:
            Binary mask as boolean numpy array (H, W)
        """
        h, w = image_shape
        
        # Convert normalized box to pixel coordinates for SAM2
        box_pixels = np.array([
            box[0] * w,  # x1
            box[1] * h,  # y1
            box[2] * w,  # x2
            box[3] * h   # y2
        ])
        
        # SAM2 expects box in xyxy format
        masks, scores, _ = self.sam2_predictor.predict(
            point_coords=None,
            point_labels=None,
            box=box_pixels[None, :],  # Add batch dimension
            multimask_output=False,
        )
        
        # Return the best mask (first one when multimask_output=False)
        return masks[0]
    
    def _post_process_mask(
        self, 
        mask: np.ndarray,
        min_area: int = 100,
        morphology_kernel_size: int = 5
    ) -> Optional[np.ndarray]:
        """
        Clean up mask with morphological operations.
        
        Args:
            mask: Binary mask (H, W)
            min_area: Minimum area in pixels to keep
            morphology_kernel_size: Kernel size for morphological operations
            
        Returns:
            Cleaned binary mask or None if invalid
        """
        # Convert to uint8 for OpenCV
        mask_uint8 = (mask > 0).astype(np.uint8) * 255
        
        # Morphological closing to fill small holes
        kernel = np.ones((morphology_kernel_size, morphology_kernel_size), np.uint8)
        mask_uint8 = cv2.morphologyEx(mask_uint8, cv2.MORPH_CLOSE, kernel)
        
        # Morphological opening to remove small noise
        mask_uint8 = cv2.morphologyEx(mask_uint8, cv2.MORPH_OPEN, kernel)
        
        # Check minimum area
        if mask_uint8.sum() / 255 < min_area:
            return None
        
        return mask_uint8 > 0
    
    def _filter_overlapping_masks(
        self, 
        detections: List[Detection],
        iou_threshold: float = 0.5
    ) -> List[Detection]:
        """
        Remove overlapping detections using Non-Maximum Suppression.
        
        Keeps detection with highest confidence when IoU exceeds threshold.
        
        Args:
            detections: List of Detection objects (should be sorted by confidence)
            iou_threshold: IoU threshold for considering masks as overlapping
            
        Returns:
            Filtered list of detections
        """
        if len(detections) <= 1:
            return detections
        
        keep = []
        
        for i, det_i in enumerate(detections):
            should_keep = True
            
            # Check against all previously kept detections
            for det_kept in keep:
                iou = self._compute_mask_iou(det_i.mask, det_kept.mask)
                
                if iou > iou_threshold:
                    should_keep = False
                    break
            
            if should_keep:
                keep.append(det_i)
        
        return keep
    
    @staticmethod
    def _compute_mask_iou(mask1: np.ndarray, mask2: np.ndarray) -> float:
        """Compute Intersection over Union for two binary masks."""
        intersection = np.logical_and(mask1, mask2).sum()
        union = np.logical_or(mask1, mask2).sum()
        
        if union == 0:
            return 0.0
        
        return float(intersection) / float(union)
    
    def visualize_detections(
        self,
        image: np.ndarray,
        detections: List[Detection],
        alpha: float = 0.5,
        show_boxes: bool = True,
        show_labels: bool = True
    ) -> np.ndarray:
        """
        Create a visualization of detections overlaid on the image.
        
        Args:
            image: Input image in BGR format
            detections: List of Detection objects
            alpha: Transparency for mask overlay [0, 1]
            show_boxes: Whether to draw bounding boxes
            show_labels: Whether to draw text labels
            
        Returns:
            Visualization image in BGR format
        """
        vis_image = image.copy()
        
        # Generate distinct colors for each detection
        colors = self._generate_colors(len(detections))
        
        for detection, color in zip(detections, colors):
            # Draw mask overlay
            mask_colored = np.zeros_like(vis_image)
            mask_colored[detection.mask] = color
            vis_image = cv2.addWeighted(vis_image, 1.0, mask_colored, alpha, 0)
            
            if show_boxes:
                # Draw bounding box
                x1, y1, x2, y2 = detection.bbox
                cv2.rectangle(vis_image, (x1, y1), (x2, y2), color, 2)
            
            if show_labels:
                # Draw label with confidence
                x1, y1, _, _ = detection.bbox
                label_text = f"{detection.label}: {detection.confidence:.2f}"
                
                # Draw text background
                (text_w, text_h), _ = cv2.getTextSize(
                    label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
                )
                cv2.rectangle(
                    vis_image, 
                    (x1, y1 - text_h - 10), 
                    (x1 + text_w, y1), 
                    color, 
                    -1
                )
                
                # Draw text
                cv2.putText(
                    vis_image,
                    label_text,
                    (x1, y1 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (255, 255, 255),
                    2
                )
        
        return vis_image
    
    @staticmethod
    def _generate_colors(n: int) -> List[Tuple[int, int, int]]:
        """Generate n distinct colors in BGR format."""
        colors = []
        for i in range(n):
            hue = int(180 * i / max(n, 1))
            color_hsv = np.uint8([[[hue, 255, 255]]])
            color_bgr = cv2.cvtColor(color_hsv, cv2.COLOR_HSV2BGR)[0, 0]
            colors.append(tuple(map(int, color_bgr)))
        return colors


if __name__ == "__main__":
    """
    Simple test script to verify the segmenter works.
    """
    import sys
    
    if len(sys.argv) < 3:
        print("Usage: python cube_segmenter.py <image_path> <text_prompt>")
        print("Example: python cube_segmenter.py test.jpg 'green cube'")
        sys.exit(1)
    
    image_path = sys.argv[1]
    text_prompt = sys.argv[2]
    
    # Load image
    image = cv2.imread(image_path)
    if image is None:
        print(f"Error: Could not load image from {image_path}")
        sys.exit(1)
    
    print(f"Testing segmentation on {image_path}")
    print(f"Text prompt: '{text_prompt}'")
    
    # Create segmenter
    segmenter = CubeSegmenter()
    
    # Run segmentation
    detections = segmenter.segment(image, text_prompt, confidence_threshold=0.3)
    
    print(f"\nFound {len(detections)} detections:")
    for i, det in enumerate(detections):
        print(f"  {i+1}. {det.label} - confidence: {det.confidence:.3f}, area: {det.area} pixels")
    
    # Visualize
    if len(detections) > 0:
        vis_image = segmenter.visualize_detections(image, detections)
        cv2.imshow("Detections", vis_image)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
        
        # Optionally save
        output_path = image_path.replace('.', '_detected.')
        cv2.imwrite(output_path, vis_image)
        print(f"\nSaved visualization to: {output_path}")
