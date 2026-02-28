# Quick Start Guide - CubeSegmenter

## What We've Built

**Script 1: `cube_segmenter.py`** - The core segmentation class
- Pure Python, no ROS dependencies
- Uses GroundingDINO + SAM2 for text-prompted segmentation
- Can be imported and used anywhere

**Supporting Files:**
- `test_segmenter_offline.py` - Test the segmenter with saved images
- `extract_images_from_bag.py` - Extract images from ROS bags for testing
- `requirements_segmenter.txt` - Python dependencies
- `README_SEGMENTER.md` - Full documentation

## Installation (5 minutes)

### 1. Install Dependencies

```bash
# PyTorch (choose your CUDA version)
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118

# Core packages
pip install opencv-python numpy

# GroundingDINO
pip install groundingdino-py

# SAM2
pip install git+https://github.com/facebookresearch/segment-anything-2.git

# For bag extraction (optional)
pip install rosbags
```

### 2. Verify Installation

```bash
python -c "import torch; print(f'PyTorch: {torch.__version__}, CUDA: {torch.cuda.is_available()}')"
python -c "import groundingdino; print('GroundingDINO: OK')"
python -c "import sam2; print('SAM2: OK')"
```

## Testing (Without ROS)

### Option A: Test with Your Own Image

```bash
# Run the test script
python test_segmenter_offline.py --image your_image.jpg --prompt "green cube"
```

### Option B: Extract Images from ROS Bag

```bash
# Terminal 1 - Play the bag (need ROS2 sourced for this)
source /opt/ros/humble/setup.bash  # Only for playing the bag
ros2 bag play /mnt/d/bags/crl/franka_cam/cam_all_rgb_pts_d_frame20260209_190600/cam_all_rgb_pts_d_frame20260209_190600_0.db3

# Terminal 2 - Save images (need ROS2 sourced)
source /opt/ros/humble/setup.bash
ros2 run image_view extract_images image:=/k4a/rgb/image_raw
# This saves to current directory as frameXXXX.jpg
```

```bash
# First, extract images from your bag
python extract_images_from_bag.py your_bag.db3 \
    --topic /k4a/rgb/image_raw \
    --output test_images/ \
    --max 10

# Then test the segmenter
python test_segmenter_offline.py \
    --image test_images/frame_000000_t0.000.jpg \
    --prompt "green cube" \
    --confidence 0.3
```



## Using in Python Code

```python
from cube_segmenter import CubeSegmenter
import cv2

# Initialize once
segmenter = CubeSegmenter(device='cuda')

# Load image
image = cv2.imread('test.jpg')

# Detect cubes
detections = segmenter.segment(image, "green cube", confidence_threshold=0.3)

# Use the results
for det in detections:
    print(f"Found {det.label} at confidence {det.confidence:.2f}")
    
    # The mask is a boolean array
    masked_points = image[det.mask]  # Extract pixels inside mask
    
    # Or visualize
    vis = segmenter.visualize_detections(image, detections)
    cv2.imshow('Result', vis)
    cv2.waitKey(0)
```


## File Structure for Your Package

```
cube_detection/
├── cube_detection/
│   ├── __init__.py
│   ├── cube_segmenter.py              # ← This file (Script 1)
│   └── cube_detection_node.py         # ← To be created (Script 2)
├── launch/
│   └── cube_detection.launch.py
├── config/
│   └── params.yaml
├── test/
│   ├── test_segmenter_offline.py      # ← This file
│   └── extract_images_from_bag.py     # ← This file
├── requirements.txt                    # ← requirements_segmenter.txt
├── README.md
└── package.xml
```
