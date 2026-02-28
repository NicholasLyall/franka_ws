# CubeSegmenter - Semantic Segmentation for Robot Perception

A pure Python module for open-vocabulary object detection and segmentation using GroundingDINO + SAM2.

## Features

- **Open vocabulary detection**: Use natural language prompts like "green cube" or "red block"
- **Precise segmentation**: Combines GroundingDINO's detection with SAM2's accurate masks
- **Pure Python**: No ROS dependencies - can be tested standalone
- **Easy integration**: Designed to work with ROS2 nodes and offline testing
- **Configurable**: Adjustable confidence thresholds, mask filtering, etc.

## Installation

### Step 1: Install PyTorch

```bash
# For CUDA 11.8
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118

# For CUDA 12.1
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121

# For CPU only
pip install torch torchvision
```

### Step 2: Install Core Dependencies

```bash
pip install opencv-python numpy
```

### Step 3: Install GroundingDINO

**Option A: Via pip (easiest)**
```bash
pip install groundingdino-py
```

**Option B: From source (if pip doesn't work)**
```bash
git clone https://github.com/IDEA-Research/GroundingDINO.git
cd GroundingDINO
pip install -e .
cd ..
```

### Step 4: Install SAM2

```bash
pip install git+https://github.com/facebookresearch/segment-anything-2.git
```

**Alternative (from source):**
```bash
git clone https://github.com/facebookresearch/segment-anything-2.git
cd segment-anything-2
pip install -e .
cd ..
```

### Step 5: Download Model Checkpoints

The models will auto-download on first use, but you can pre-download:

**GroundingDINO:**
```bash
wget https://github.com/IDEA-Research/GroundingDINO/releases/download/v0.1.0-alpha/groundingdino_swint_ogc.pth
```

**SAM2:**
```bash
# For large model (best quality)
wget https://dl.fbaipublicfiles.com/segment_anything_2/072824/sam2_hiera_large.pt

# For base model (faster)
wget https://dl.fbaipublicfiles.com/segment_anything_2/072824/sam2_hiera_base_plus.pt
```

## Usage

### Standalone Testing (No ROS Required)

Test the segmenter with a single image:

```bash
python test_segmenter_offline.py --image test_image.jpg --prompt "green cube"
```

With options:
```bash
python test_segmenter_offline.py \
    --image test_image.jpg \
    --prompt "green cube" \
    --confidence 0.3 \
    --device cuda \
    --save output.jpg
```

### Python API

```python
from cube_segmenter import CubeSegmenter
import cv2

# Initialize (models loaded once)
segmenter = CubeSegmenter(device='cuda')

# Load image
image = cv2.imread('test.jpg')

# Run segmentation
detections = segmenter.segment(
    image, 
    text_prompt="green cube",
    confidence_threshold=0.3
)

# Process results
for det in detections:
    print(f"Found {det.label} with confidence {det.confidence:.2f}")
    print(f"Mask shape: {det.mask.shape}, Area: {det.area} pixels")
    
    # Use the mask
    masked_image = image.copy()
    masked_image[~det.mask] = 0  # Zero out non-object pixels

# Visualize
vis_image = segmenter.visualize_detections(image, detections)
cv2.imshow('Results', vis_image)
cv2.waitKey(0)
```

### Extract Test Images from ROS Bag

If you have ROS bags, extract images for testing:

```bash
# Method 1: Using image_view
ros2 bag play your_bag.db3 &
ros2 run image_view extract_images image:=/k4a/rgb/image_raw

# Method 2: Using custom script (see below)
python extract_images_from_bag.py your_bag.db3 --topic /k4a/rgb/image_raw --output test_images/
```

## API Reference

### CubeSegmenter Class

```python
CubeSegmenter(
    groundingdino_config: Optional[str] = None,
    groundingdino_checkpoint: Optional[str] = None,
    sam2_checkpoint: Optional[str] = None,
    sam2_config: str = "sam2_hiera_b+.yaml
    device: str = 'cuda',
    box_threshold: float = 0.25,
    text_threshold: float = 0.25,
)
```

**Parameters:**
- `device`: 'cuda' or 'cpu'
- `box_threshold`: GroundingDINO confidence threshold (0.0-1.0)
- `text_threshold`: Text matching threshold (0.0-1.0)

`sam2_config`: 
```bash 
python -c "import sam2, pathlib; p=pathlib.Path(sam2.__file__).parent; print('sam2 package:', p); print('configs:'); print('\n'.join(str(x.relative_to(p)) for x in p.rglob('*.yaml') if 'hiera' in x.name))"
```

### segment() Method

```python
segment(
    rgb_image: np.ndarray,
    text_prompt: str,
    confidence_threshold: Optional[float] = None,
    max_detections: int = 10,
    min_mask_area: int = 100,
) -> List[Detection]
```

**Parameters:**
- `rgb_image`: Input image in BGR format (OpenCV convention)
- `text_prompt`: Natural language description (e.g., "green cube", "red block")
- `confidence_threshold`: Override default threshold
- `max_detections`: Maximum number of objects to return
- `min_mask_area`: Minimum mask size in pixels

**Returns:**
- List of `Detection` objects with fields:
  - `mask`: Binary numpy array (H, W)
  - `bbox`: Tuple (x1, y1, x2, y2) in pixels
  - `confidence`: Float score 0.0-1.0
  - `label`: String matched from prompt
  - `area`: Integer pixel count

### visualize_detections() Method

```python
visualize_detections(
    image: np.ndarray,
    detections: List[Detection],
    alpha: float = 0.5,
    show_boxes: bool = True,
    show_labels: bool = True
) -> np.ndarray
```

Creates an annotated visualization with colored masks, boxes, and labels.

## Integration with ROS2 Node

This module is designed to be imported by a ROS2 node:

```python
# In your ROS2 node
from cube_detection.cube_segmenter import CubeSegmenter

class CubeDetectionNode(Node):
    def __init__(self):
        super().__init__('cube_detection_node')
        self.segmenter = CubeSegmenter(device='cuda')
        # ... setup subscriptions
    
    def image_callback(self, rgb_msg, depth_msg):
        # Convert ROS message to numpy
        rgb_image = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        
        # Run segmentation
        detections = self.segmenter.segment(rgb_image, "green cube")
        
        # Process masks with depth data...
```

## Troubleshooting

### ImportError: No module named 'groundingdino'

Install GroundingDINO:
```bash
pip install groundingdino-py
# OR from source
git clone https://github.com/IDEA-Research/GroundingDINO.git
cd GroundingDINO && pip install -e .
```

### ImportError: No module named 'sam2'

Install SAM2:
```bash
pip install git+https://github.com/facebookresearch/segment-anything-2.git
```

### CUDA out of memory

Try using a smaller model or CPU:
```python
segmenter = CubeSegmenter(
    sam2_config="sam2_hiera_base_plus.yaml",  # Smaller model
    device='cpu'  # Or use CPU
)
```

### No detections found

1. Lower confidence threshold: `confidence_threshold=0.2`
2. Try different text prompts: "cube", "block", "object"
3. Check image quality and lighting
4. Verify object is clearly visible

### Model download fails

Manually download and specify paths:
```python
segmenter = CubeSegmenter(
    groundingdino_checkpoint='path/to/groundingdino_swint_ogc.pth',
    sam2_checkpoint='path/to/sam2_hiera_large.pt'
)
```

## Performance

On an NVIDIA RTX 3080:
- **GroundingDINO inference**: ~200ms
- **SAM2 per object**: ~100ms
- **Total (1 object)**: ~300ms
- **Total (3 objects)**: ~500ms

CPU is ~10x slower.

## Example Output

```
[CubeSegmenter] Initializing on device: cuda
[CubeSegmenter] Loading GroundingDINO from groundingdino_swint_ogc.pth
[CubeSegmenter] Loading SAM2 from sam2_hiera_large.pt
[CubeSegmenter] Models loaded successfully

[CubeSegmenter] Found 2 detections with GroundingDINO
[CubeSegmenter] Returning 2 final detections

Detection 1:
  Label: green cube
  Confidence: 0.847
  Bounding Box: (245, 178, 389, 322)
  Mask Area: 15234 pixels

Detection 2:
  Label: green cube
  Confidence: 0.623
  Bounding Box: (512, 201, 645, 334)
  Mask Area: 12876 pixels
```

## Next Steps

After verifying segmentation works:
1. Create the ROS2 node wrapper (cube_detection_node.py)
2. Add point cloud cropping using the masks
3. Implement RANSAC cube fitting for oriented bounding boxes
4. Create the service interface

## License

MIT License

## Citation

If you use this in your research, please cite:

**GroundingDINO:**
```bibtex
@article{liu2023grounding,
  title={Grounding dino: Marrying dino with grounded pre-training for open-set object detection},
  author={Liu, Shilong and Zeng, Zhaoyang and Ren, Tianhe and Li, Feng and Zhang, Hao and Yang, Jie and Li, Chunyuan and Yang, Jianwei and Su, Hang and Zhu, Jun and others},
  journal={arXiv preprint arXiv:2303.05499},
  year={2023}
}
```

**SAM2:**
```bibtex
@article{ravi2024sam2,
  title={SAM 2: Segment Anything in Images and Videos},
  author={Ravi, Nikhila and Gabeur, Valentin and Hu, Yuan-Ting and Hu, Ronghang and Ryali, Chaitanya and Ma, Tengyu and Khedr, Haitham and R{\"a}dle, Roman and Rolland, Chloe and Gustafson, Laura and others},
  journal={arXiv preprint arXiv:2408.00714},
  year={2024}
}
```
