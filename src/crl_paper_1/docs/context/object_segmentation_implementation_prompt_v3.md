# Object Segmentation Packages - Implementation Prompt

## Project Context

This is part of a multi-robot collaborative manipulation research project. We need object detection and point cloud extraction for robotic pick-and-place tasks. The system uses GroundingDINO (open-vocabulary detection) + SAM2 (segmentation) to detect objects from natural language prompts and extract 3D point clouds from RGB-D data.

**Why network-based architecture:**
- ML dependencies (PyTorch, GroundingDINO, SAM2) conflict with ROS2's colcon build system
- Solution: ML code runs in isolated Python environment, communicates with ROS2 nodes via HTTP
- This allows clean separation and independent testing of components

## Task Overview

Create three Python packages for object segmentation:

1. **object_segmentation** - Core ML package (GroundingDINO + SAM2 pipeline, NO ROS2, NO Flask)
2. **obj_seg_server** - Flask HTTP server wrapping object_segmentation (NO ROS2)
3. **obj_seg_client** - HTTP client for calling server (NO ROS2, pure Python)

## Reference Implementation

The user has provided working example code that implements this functionality:

- [cube_segmenter.py](/src/crl_paper_1/perception/examples/cube_segmenter.py)
- [test_segmenter_offline.py](/src/crl_paper_1/perception/examples/test_segmenter_offline.py)
- [test_depth_mask_alignment.py](/src/crl_paper_1/perception/examples/test_depth_mask_alignment.py)
- [requirements_segmenter.txt](/src/crl_paper_1/perception/examples/requirements_segmenter.txt)

Study these files to understand the existing implementation. Your task is to refactor this into the three-package architecture described below.

---

## Package 1: object_segmentation

**Purpose:** Pure Python package for object detection and point cloud extraction. NO ROS2 dependencies.

### Package Structure

```
object_segmentation/
├── setup.py
├── object_segmentation/
│   ├── __init__.py
│   ├── segmenter.py              # Main segmentation pipeline class
│   ├── selectors.py              # Object selection strategies
│   ├── pointcloud_utils.py       # Depth image → point cloud conversion
│   └── visualization.py          # Debug visualization utilities
├── config/
│   └── default.yaml              # Default configuration
├── test/
│   ├── test_segmentation.py     # Unit tests
│   └── test_offline.py          # Offline test with sample images
└── README.md
```

### Key Components

#### segmenter.py

Create a `Segmenter` class that encapsulates the full pipeline:

```python
class Segmenter:
    """
    Object segmentation using GroundingDINO + SAM2.
    
    Takes RGB image and text prompt, returns segmentation masks.
    """
    
    def __init__(self, config_path: Optional[str] = None, device: str = 'cuda'):
        """
        Initialize models.
        
        Args:
            config_path: Path to YAML config file (uses default if None)
            device: 'cuda' or 'cpu'
            
        Note:
            Model initialization must occur once in __init__ and models must be 
            reused across all calls to segment(). Do not reload models per request.
            
            Model loading failures should raise exceptions with descriptive messages
            and allow the program to exit - these are configuration errors that must
            be fixed before the server can run.
        """
        # Load config
        # Initialize GroundingDINO
        # Initialize SAM2
        # Initialize selector strategy from config
        
    def segment(self, image: np.ndarray, prompt: str) -> List[Detection]:
        """
        Detect and segment all objects matching prompt.
        
        Args:
            image: RGB/BGR/BGRA image as numpy array (H, W, C), uint8
                   Must have 3 or 4 channels
                   Will be converted to RGB internally for model inference
            prompt: Natural language description (e.g., "small red cube")
            
        Returns:
            List of ALL Detection objects found (unordered).
            Returns empty list if no objects detected.
            
        Raises:
            ValueError: If image has wrong dtype or number of channels
            
        Note:
            This method returns all detections without filtering or selection.
            Use select_best() to apply selection strategy and filtering.
        """
        # Validate input
        if image.dtype != np.uint8:
            raise ValueError(f"Image must be uint8, got {image.dtype}")
        if len(image.shape) != 3 or image.shape[2] not in [3, 4]:
            raise ValueError(f"Image must have 3 or 4 channels, got shape {image.shape}")
        
        # Convert BGRA to BGR if needed
        if image.shape[2] == 4:
            image = image[:, :, :3]
        
        # Run GroundingDINO to get bounding boxes
        # Filter by box_threshold and text_threshold from config
        # Run SAM2 on boxes to get masks
        # Return all detections (unordered)
    
    def select_best(self, detections: List[Detection]) -> Optional[Detection]:
        """
        Apply selection strategy to choose best detection.
        
        Args:
            detections: List of Detection objects from segment()
            
        Returns:
            Best detection according to selector strategy, or None if all filtered.
            
        Note:
            Applies min_confidence threshold from config.
            If all detections are filtered by selection strategy, returns None.
        """
        # Apply configured selector strategy (e.g., MaxConfidenceSelector)
        # Filter by min_confidence threshold
        # Return best detection or None
```

**Detection object:**
```python
@dataclass
class Detection:
    bbox: Tuple[int, int, int, int]  # x1, y1, x2, y2
    mask: np.ndarray                  # Binary mask (H, W), bool or uint8
    confidence: float                 # Detection confidence
    label: str                        # Object label from prompt
    area: int                         # Number of pixels in mask
```

#### selectors.py

Implement selection strategies for when multiple objects are detected:

```python
class MaxConfidenceSelector:
    """
    Select detection with highest confidence score.
    
    Filters out detections below min_confidence threshold.
    """
    
    def __init__(self, min_confidence: float = 0.5):
        """
        Args:
            min_confidence: Minimum confidence threshold (from config)
        """
        self.min_confidence = min_confidence
    
    def select(self, detections: List[Detection]) -> Optional[Detection]:
        """
        Return detection with max confidence, or None if all filtered.
        
        Args:
            detections: List of Detection objects
            
        Returns:
            Detection with highest confidence >= min_confidence, or None
        """
        # Filter detections by min_confidence
        # Return detection with max confidence from filtered list
        # Return None if all detections filtered out
```

**Note:** Only implement `MaxConfidenceSelector` for now. Other strategies (closest to ROI, manual debug) can be added later.

#### pointcloud_utils.py

Implement depth image to point cloud conversion:

```python
def depth_to_pointcloud(
    depth_image: np.ndarray,
    mask: np.ndarray,
    camera_intrinsics: CameraIntrinsics
) -> np.ndarray:
    """
    Convert masked depth image to 3D point cloud.
    
    Args:
        depth_image: Depth image (H, W), float32, values in meters
        mask: Binary mask (H, W), bool or uint8, True/1 for object pixels
        camera_intrinsics: Camera parameters (fx, fy, cx, cy)
        
    Returns:
        Point cloud as (N, 3) numpy array, float32, in camera optical frame
        
    Implementation Requirements:
        - MUST be fully vectorized using NumPy operations (no Python loops over pixels)
        - Filter out zero/invalid depth values
        - Filter out points beyond reasonable distance (e.g., >5m)
        - Return empty array if no valid points
        
    Note:
        All depth images must already be float32 in meters. No automatic unit
        conversion is performed. This matches ROS2 depth_to_rgb topic format.
    """
    pass

@dataclass
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
```

**Important:** Study the test_depth_mask_alignment.py reference to understand the depth→pointcloud conversion math.

#### visualization.py

Provide debug visualization utilities:

```python
def visualize_detections(
    image: np.ndarray,
    detections: List[Detection],
    alpha: float = 0.5,
    show_boxes: bool = True,
    show_labels: bool = True
) -> np.ndarray:
    """
    Create visualization of detections overlaid on image.
    
    Returns BGR image for display/saving.
    """
    pass
```

### Configuration

#### Configuration Hierarchy and Responsibilities

**object_segmentation Package Responsibilities:**
- ML model settings (paths, detection thresholds)
- Selector strategy parameters
- Does NOT handle: camera intrinsics, network settings, 3D operations

**obj_seg_server Package Responsibilities:**
- Network settings (host, port)
- Device selection (cuda/cpu)
- Camera intrinsics (for depth→pointcloud conversion in server)
- Which object_segmentation config to use

**Configuration Precedence (Simple - No Merging):**
1. object_segmentation uses its `config/default.yaml` by default
2. Server can optionally specify a different object_segmentation config path
   via `object_segmentation_config` in server.yaml (complete replacement, not merge)
3. Server's camera intrinsics are independent (not in object_segmentation config)

**Why camera intrinsics are in server config:**
The server performs depth→pointcloud conversion (3D operation) after segmentation (2D).
The object_segmentation package only does 2D detection/segmentation and doesn't need
camera parameters. Different robots with different cameras can share the same
object_segmentation config but have different server configs.

**config/default.yaml:**

```yaml
models:
  groundingdino_config: "path/to/groundingdino/config.py"
  groundingdino_weights: "path/to/groundingdino/weights.pth"
  sam2_checkpoint: "path/to/sam2/checkpoint.pth"
  sam2_model_cfg: "sam2_hiera_l.yaml"

detection:
  box_threshold: 0.35           # Min confidence for bounding box
  text_threshold: 0.25          # Text similarity threshold
  min_confidence: 0.5           # Reject detections below this
  selector_strategy: "max_confidence"

camera:
  # Azure Kinect intrinsics (example - user will provide actual values)
  fx: 614.0
  fy: 614.0
  cx: 320.0
  cy: 240.0

pointcloud:
  max_depth: 5.0               # Maximum valid depth in meters
```

### Error Handling

**Critical errors that should crash the program:**
- Model loading failure → Print descriptive error and exit
- Out of memory → Print descriptive error and exit
- Invalid config file → Print descriptive error and exit

**Recoverable errors that return failure:**
- No detections found → `success=false, message="No objects detected matching '{prompt}'"`
- All detections filtered by selection strategy → `success=false, message="All detections filtered by selection strategy"`
- Invalid depth data (all zeros, all NaN, etc.) → `success=false, message="Invalid depth data: [reason]"`
- Empty point cloud after filtering → `success=false, message="No valid points in point cloud"`

### Testing

Create two test scripts:

1. **test_segmentation.py** - Unit tests using pytest
   - Use mocking to avoid loading heavy models during unit tests
   - Test detection filtering logic
   - Test selector strategies with mock detections
   - Test error handling for invalid inputs

2. **test_offline.py** - Manual end-to-end test script
   - Interactive test with sample images (similar to test_segmenter_offline.py reference)
   - Actually loads models and runs full pipeline
   - For manual verification during development, not automated CI
   - Should support command-line arguments for image path and prompt

---

## Package 2: obj_seg_server

**Purpose:** Flask HTTP server that wraps object_segmentation. NO ROS2 dependencies.

### Package Structure

```
obj_seg_server/
├── obj_seg_server.py            # Flask application
├── config/
│   └── server.yaml              # Server configuration
├── requirements.txt
├── test_server.sh               # Curl test script
└── README.md
```

### Flask Server Implementation

**obj_seg_server.py:**

```python
from flask import Flask, request, jsonify
from object_segmentation import Segmenter, CameraIntrinsics
from object_segmentation.pointcloud_utils import depth_to_pointcloud
import numpy as np
import base64
import yaml

app = Flask(__name__)

# Global segmenter instance (loaded on startup)
segmenter = None
camera_intrinsics = None

def load_config(config_path: str):
    """Load server configuration."""
    # Load server.yaml
    # Optionally load custom object_segmentation config
    pass

def encode_array(arr: np.ndarray) -> str:
    """Encode numpy array to base64 string."""
    return base64.b64encode(arr.tobytes()).decode('utf-8')

def decode_array(data: str, shape: tuple, dtype) -> np.ndarray:
    """Decode base64 string to numpy array."""
    arr_bytes = base64.b64decode(data)
    return np.frombuffer(arr_bytes, dtype=dtype).reshape(shape)

@app.route('/health', methods=['GET'])
def health_check():
    """Health check endpoint."""
    return jsonify({
        'status': 'ready',
        'model_loaded': segmenter is not None
    })

@app.route('/detect', methods=['POST'])
def detect():
    """
    Main detection endpoint.
    
    Request JSON:
    {
        "prompt": "small red cube",
        "rgb_image": "<base64_encoded_numpy_array>",
        "rgb_shape": [height, width, channels],
        "depth_image": "<base64_encoded_numpy_array>",
        "depth_shape": [height, width]
    }
    
    Response JSON:
    {
        "success": true/false,
        "pointcloud": "<base64_encoded_numpy_array>",  # Nx3 float32, or null
        "pointcloud_shape": [N, 3],  # or null
        "message": "Detected object" or error message
    }
    
    Note:
        Server is single-threaded. The global segmenter instance is not thread-safe.
        Run Flask with default settings (no threading/multiprocessing).
    """
    try:
        # Parse request
        data = request.get_json()
        prompt = data['prompt']
        
        # Decode RGB image (convert BGRA to BGR if needed)
        rgb_shape = tuple(data['rgb_shape'])
        rgb_image = decode_array(data['rgb_image'], rgb_shape, np.uint8)
        if rgb_image.shape[2] == 4:  # BGRA -> BGR
            rgb_image = rgb_image[:, :, :3]
        
        # Decode depth image (must be float32 in meters)
        depth_shape = tuple(data['depth_shape'])
        depth_image = decode_array(data['depth_image'], depth_shape, np.float32)
        
        # Run segmentation (get all detections)
        detections = segmenter.segment(rgb_image, prompt)
        
        if len(detections) == 0:
            return jsonify({
                'success': False,
                'pointcloud': None,
                'pointcloud_shape': None,
                'message': f"No objects detected matching '{prompt}'"
            })
        
        # Apply selection strategy
        detection = segmenter.select_best(detections)
        
        if detection is None:
            return jsonify({
                'success': False,
                'pointcloud': None,
                'pointcloud_shape': None,
                'message': 'All detections filtered by selection strategy'
            })
        
        # Generate point cloud
        pointcloud = depth_to_pointcloud(
            depth_image, 
            detection.mask,
            camera_intrinsics
        )
        
        if len(pointcloud) == 0:
            return jsonify({
                'success': False,
                'pointcloud': None,
                'pointcloud_shape': None,
                'message': 'No valid points in point cloud'
            })
        
        # Encode point cloud
        pc_encoded = encode_array(pointcloud)
        
        return jsonify({
            'success': True,
            'pointcloud': pc_encoded,
            'pointcloud_shape': list(pointcloud.shape),
            'message': f"Detected '{detection.label}'"
        })
        
    except KeyError as e:
        return jsonify({
            'success': False,
            'pointcloud': None,
            'pointcloud_shape': None,
            'message': f'Missing required field: {e}'
        }), 400
        
    except Exception as e:
        return jsonify({
            'success': False,
            'pointcloud': None,
            'pointcloud_shape': None,
            'message': f'Server error: {str(e)}'
        }), 500

def main():
    """Main entry point."""
    import argparse
    parser = argparse.ArgumentParser(description='Object segmentation server')
    parser.add_argument('--config', type=str, 
                       default='config/server.yaml',
                       help='Path to server config file')
    parser.add_argument('--host', type=str, default=None,
                       help='Server host (overrides config)')
    parser.add_argument('--port', type=int, default=None,
                       help='Server port (overrides config)')
    args = parser.parse_args()
    
    # Load configuration
    global segmenter, camera_intrinsics
    config = load_config(args.config)
    
    # Initialize segmenter (will crash if model loading fails - this is intentional)
    segmenter = Segmenter(
        config_path=config.get('object_segmentation_config'),
        device=config.get('device', 'cuda')
    )
    
    # Load camera intrinsics
    cam_cfg = config['camera']
    camera_intrinsics = CameraIntrinsics(
        fx=cam_cfg['fx'],
        fy=cam_cfg['fy'],
        cx=cam_cfg['cx'],
        cy=cam_cfg['cy']
    )
    
    print(f"Object segmentation server starting...")
    print(f"  Device: {config.get('device', 'cuda')}")
    print(f"  Camera: fx={camera_intrinsics.fx}, fy={camera_intrinsics.fy}")
    
    # Start server
    host = args.host or config['server']['host']
    port = args.port or config['server']['port']
    
    print(f"  Listening on: http://{host}:{port}")
    print(f"Ready!")
    
    app.run(host=host, port=port, debug=False)

if __name__ == '__main__':
    main()
```

### Configuration

**config/server.yaml:**

```yaml
server:
  host: "0.0.0.0"              # Listen on all interfaces (for network access)
  port: 5000

device: "cuda"                 # or "cpu"

# Path to object_segmentation config (optional - uses default if not specified)
object_segmentation_config: null

# Camera intrinsics (required for point cloud generation)
camera:
  fx: 614.0                    # [USER: Replace with actual values]
  fy: 614.0
  cx: 320.0
  cy: 240.0
```

### Network Communication Details

**Image Encoding for HTTP Transmission:**

- **RGB image (bgra8 from ROS → bgr8):**
  - Client converts BGRA to BGR (drop alpha channel)
  - Shape: (H, W, 3), dtype: uint8
  - Encode: `base64.b64encode(rgb_image.tobytes())`
  - Transmit: Base64 string + shape as JSON

- **Depth image (32FC1 from ROS):**
  - **Server requirement:** Must be float32 in meters
  - Shape: (H, W), dtype: float32
  - Encode: `base64.b64encode(depth_image.tobytes())`
  - Transmit: Base64 string + shape as JSON

**Client-Side Preprocessing:**
Test scripts and clients are responsible for converting depth images to the
required format before transmission:
- ROS2 depth_to_rgb topics are already float32 in meters → no conversion needed
- Depth PNG files are typically uint16 in millimeters → divide by 1000.0
- Server does NOT perform automatic unit conversion

**Why numpy arrays not JPEG/PNG?**
- Lossless transmission required for depth
- Simple encode/decode
- No format ambiguity
- Matches what segmentation code expects

### Testing

Create **test_server.sh** script with curl commands:

```bash
#!/bin/bash
# Test health check
curl http://localhost:5000/health

# Test detection (requires encoding sample images)
# [Include example curl command for /detect endpoint]
```

---

## Package 3: obj_seg_client

**Purpose:** Python HTTP client for calling obj_seg_server. NO ROS2 dependencies - pure Python library.

### Package Structure

```
obj_seg_client/
├── setup.py
├── obj_seg_client/
│   ├── __init__.py
│   └── client.py               # HTTP client implementation
├── test/
│   ├── test_client.py          # Test client against running server
│   └── test_offline_client.py  # Offline test: load files, call server, save PLY
└── README.md
```

### Client Implementation

**client.py:**

```python
import requests
import numpy as np
import base64
from typing import Optional, Tuple

class SegmentationClient:
    """
    HTTP client for object segmentation server.
    
    Pure Python, no ROS2 dependencies. Can be used by:
    - ROS2 nodes
    - Test scripts
    - Any Python code needing object detection
    """
    
    def __init__(self, server_url: str = "http://localhost:5000", timeout: float = 30.0):
        """
        Initialize client.
        
        Args:
            server_url: Full URL to segmentation server (e.g., "http://192.168.1.100:5000")
            timeout: Request timeout in seconds
        """
        self.server_url = server_url.rstrip('/')
        self.timeout = timeout
    
    def health_check(self) -> bool:
        """
        Check if server is ready.
        
        Returns:
            True if server is ready, False otherwise
        """
        try:
            response = requests.get(
                f"{self.server_url}/health",
                timeout=5.0
            )
            if response.status_code == 200:
                data = response.json()
                return data.get('status') == 'ready' and data.get('model_loaded', False)
            return False
        except:
            return False
    
    def detect_object(
        self,
        prompt: str,
        rgb_image: np.ndarray,
        depth_image: np.ndarray
    ) -> Tuple[bool, Optional[np.ndarray], str]:
        """
        Detect object and return point cloud.
        
        Args:
            prompt: Natural language object description (e.g., "small red cube")
            rgb_image: RGB image as numpy array, shape (H, W, 3), dtype uint8
                      Can be BGR or BGRA - will be converted to BGR
            depth_image: Depth image as numpy array, shape (H, W), dtype float32
                        Values in meters, in camera optical frame
        
        Returns:
            success: bool - Whether detection succeeded
            pointcloud: np.ndarray or None - Point cloud (N, 3) float32 in camera frame
            message: str - Success message or error description
        """
        try:
            # Convert BGRA to BGR if needed
            if rgb_image.shape[2] == 4:
                rgb_image = rgb_image[:, :, :3]
            
            # Encode images
            rgb_encoded = base64.b64encode(rgb_image.tobytes()).decode('utf-8')
            depth_encoded = base64.b64encode(depth_image.tobytes()).decode('utf-8')
            
            # Prepare request
            request_data = {
                'prompt': prompt,
                'rgb_image': rgb_encoded,
                'rgb_shape': list(rgb_image.shape),
                'depth_image': depth_encoded,
                'depth_shape': list(depth_image.shape)
            }
            
            # Call server
            response = requests.post(
                f"{self.server_url}/detect",
                json=request_data,
                timeout=self.timeout
            )
            
            if response.status_code != 200:
                return False, None, f"Server returned {response.status_code}"
            
            # Parse response
            data = response.json()
            
            if not data['success']:
                return False, None, data['message']
            
            # Decode point cloud
            pc_bytes = base64.b64decode(data['pointcloud'])
            pc_shape = tuple(data['pointcloud_shape'])
            pointcloud = np.frombuffer(pc_bytes, dtype=np.float32).reshape(pc_shape)
            
            return True, pointcloud, data['message']
            
        except requests.Timeout:
            return False, None, f"Request timeout after {self.timeout}s"
        except requests.ConnectionError:
            return False, None, f"Could not connect to server at {self.server_url}"
        except Exception as e:
            return False, None, f"Client error: {str(e)}"
```

### Testing

Create **test/test_client.py:**

```python
"""
Test obj_seg_client against running server.

Usage:
    # Start server first in another terminal:
    cd obj_seg_server
    python obj_seg_server.py
    
    # Then run this test:
    python test_client.py --image sample.jpg --depth sample_depth.png
"""

import argparse
import cv2
import numpy as np
from obj_seg_client import SegmentationClient

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--server', default='http://localhost:5000')
    parser.add_argument('--image', required=True, help='Path to RGB image')
    parser.add_argument('--depth', required=True, help='Path to depth image')
    parser.add_argument('--prompt', default='cube', help='Object to detect')
    args = parser.parse_args()
    
    # Initialize client
    client = SegmentationClient(server_url=args.server)
    
    # Check health
    print(f"Checking server at {args.server}...")
    if not client.health_check():
        print("ERROR: Server not ready!")
        return
    print("Server ready!")
    
    # Load images
    rgb = cv2.imread(args.image)
    depth = cv2.imread(args.depth, cv2.IMREAD_ANYDEPTH)
    
    # Convert depth to float32 meters (server requirement)
    if depth.dtype == np.uint16:
        # Assume millimeters (common PNG format), convert to meters
        depth = depth.astype(np.float32) / 1000.0
        print(f"  Converted depth from uint16 (mm) to float32 (m)")
    elif depth.dtype == np.float32:
        # Already in meters
        print(f"  Depth already float32, assuming meters")
    else:
        print(f"  Warning: Unexpected depth dtype {depth.dtype}, treating as meters")
        depth = depth.astype(np.float32)
    
    print(f"Loaded RGB: {rgb.shape}, Depth: {depth.shape}")
    
    # Detect
    print(f"Detecting: '{args.prompt}'...")
    success, pointcloud, message = client.detect_object(args.prompt, rgb, depth)
    
    if success:
        print(f"SUCCESS: {message}")
        print(f"Point cloud shape: {pointcloud.shape}")
        print(f"Point cloud bounds:")
        print(f"  X: [{pointcloud[:, 0].min():.3f}, {pointcloud[:, 0].max():.3f}]")
        print(f"  Y: [{pointcloud[:, 1].min():.3f}, {pointcloud[:, 1].max():.3f}]")
        print(f"  Z: [{pointcloud[:, 2].min():.3f}, {pointcloud[:, 2].max():.3f}]")
    else:
        print(f"FAILURE: {message}")

if __name__ == '__main__':
    main()
```

### Offline Test Script

Create **test/test_offline_client.py:**

```python
"""
Offline test script for obj_seg_client.

Loads RGB and depth images from files, calls segmentation server,
and saves resulting point cloud as PLY file if successful.

Usage:
    # Start server first
    cd obj_seg_server
    python obj_seg_server.py
    
    # Then run offline test
    python test_offline_client.py \
        --rgb path/to/rgb.jpg \
        --depth path/to/depth.png \
        --prompt "red cube" \
        --server http://localhost:5000 \
        --output result.ply
"""

import argparse
import cv2
import numpy as np
from pathlib import Path
from obj_seg_client import SegmentationClient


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


def main():
    parser = argparse.ArgumentParser(
        description='Offline test: load images, call server, save point cloud'
    )
    parser.add_argument('--rgb', type=str, required=True,
                       help='Path to RGB image')
    parser.add_argument('--depth', type=str, required=True,
                       help='Path to depth image (float32 in meters)')
    parser.add_argument('--prompt', type=str, required=True,
                       help='Object detection prompt (e.g., "red cube")')
    parser.add_argument('--server', type=str, default='http://localhost:5000',
                       help='Server URL (default: http://localhost:5000)')
    parser.add_argument('--output', type=str, default='result.ply',
                       help='Output PLY file path (default: result.ply)')
    
    args = parser.parse_args()
    
    # Initialize client
    print(f"Connecting to server: {args.server}")
    client = SegmentationClient(server_url=args.server)
    
    # Check server health
    if not client.health_check():
        print("ERROR: Server not ready or unreachable!")
        return 1
    print("Server ready!")
    
    # Load RGB image
    print(f"\nLoading RGB image: {args.rgb}")
    rgb = cv2.imread(args.rgb)
    if rgb is None:
        print(f"ERROR: Could not load RGB image from {args.rgb}")
        return 1
    print(f"  RGB shape: {rgb.shape}")
    
    # Load depth image (must be float32 in meters)
    print(f"Loading depth image: {args.depth}")
    depth = cv2.imread(args.depth, cv2.IMREAD_ANYDEPTH)
    if depth is None:
        print(f"ERROR: Could not load depth image from {args.depth}")
        return 1
    
    # Convert depth to float32 meters (server requirement)
    if depth.dtype == np.uint16:
        # Assume millimeters (common PNG format), convert to meters
        print(f"  Converting depth from uint16 (mm) to float32 (m)")
        depth = depth.astype(np.float32) / 1000.0
    elif depth.dtype == np.float32:
        # Already in meters
        print(f"  Depth already float32, assuming meters")
    else:
        print(f"  Warning: Unexpected depth dtype {depth.dtype}, treating as meters")
        depth = depth.astype(np.float32)
    
    print(f"  Depth shape: {depth.shape}, dtype: {depth.dtype}")
    print(f"  Depth range: {depth.min():.3f} - {depth.max():.3f} meters")
    
    # Call server
    print(f"\nDetecting: '{args.prompt}'...")
    success, pointcloud, message = client.detect_object(args.prompt, rgb, depth)
    
    if not success:
        print(f"FAILURE: {message}")
        return 1
    
    print(f"SUCCESS: {message}")
    print(f"Point cloud shape: {pointcloud.shape}")
    print(f"Point cloud bounds:")
    print(f"  X: [{pointcloud[:, 0].min():.3f}, {pointcloud[:, 0].max():.3f}] m")
    print(f"  Y: [{pointcloud[:, 1].min():.3f}, {pointcloud[:, 1].max():.3f}] m")
    print(f"  Z: [{pointcloud[:, 2].min():.3f}, {pointcloud[:, 2].max():.3f}] m")
    
    # Save PLY
    print(f"\nSaving point cloud...")
    save_pointcloud_ply(pointcloud, args.output)
    
    print("\nDone!")
    return 0


if __name__ == '__main__':
    exit(main())
```

---

## Non-Goals - Do NOT Implement

To keep scope focused and avoid over-engineering:

- ❌ Do NOT add ROS2 dependencies to any of these three packages
- ❌ Do NOT replace Flask with FastAPI or other frameworks
- ❌ Do NOT add async/await support
- ❌ Do NOT modify the HTTP API schema without explicit instruction
- ❌ Do NOT add Docker containerization
- ❌ Do NOT optimize prematurely (caching, batching, request queuing, etc.)
- ❌ Do NOT add automatic model downloading from the internet
- ❌ Do NOT add multi-threading or process pooling to the server
- ❌ Do NOT modify the core GroundingDINO/SAM2 logic from reference code
- ❌ Do NOT add additional selection strategies beyond MaxConfidenceSelector
- ❌ Do NOT perform automatic image resizing or preprocessing beyond RGB/BGR conversion

Stick to the specified architecture. Extensions can be added later if needed.

---

## Implementation Requirements

### General Guidelines

1. **Study the reference implementation** - Understand how the existing code works before refactoring
2. **Maintain functionality** - The refactored code should work as well as the reference implementation
3. **Clean separation** - No ROS2 dependencies in any of these packages
4. **Error handling** - Follow the error handling strategy described above
5. **Documentation** - Include docstrings for all public methods
6. **Type hints** - Use type hints for function signatures

### Dependencies

Refer to the provided requirements_segmenter.txt and example files for actual dependencies. Do not assume or hardcode dependency versions.

### Testing Strategy

1. **Unit tests** - Test object_segmentation in isolation
2. **Integration test** - Start server, use client, verify end-to-end
3. **Network test** - Verify server works across machines on same network

### Deliverables

Create the three packages with:
- Proper Python package structure (setup.py, __init__.py, etc.)
- Configuration files
- Test scripts
- README.md for each package explaining usage

### Usage Example (End-to-End)

```bash
# Terminal 1: Start server (in venv with torch, etc.)
cd obj_seg_server
source venv/bin/activate
python obj_seg_server.py --config config/server.yaml

# Terminal 2: Test client (no venv needed, pure Python)
cd obj_seg_client
python test/test_client.py --image test.jpg --depth test_depth.png --prompt "red cube"

# Later: Use in ROS2 node
# from obj_seg_client import SegmentationClient
# client = SegmentationClient(server_url='http://192.168.1.100:5000')
# success, pc, msg = client.detect_object('red cube', rgb, depth)
```

---

## Notes

- The server can run on a different computer than the client (e.g., GPU workstation for server, robot computer for client)
- Client only needs to know the server URL (host:port)
- All images are transmitted as base64-encoded numpy arrays for simplicity and losslessness
- Point clouds are returned in camera optical frame - client handles any coordinate transforms
- Configuration hierarchy allows server to override object_segmentation defaults if needed

## Questions?

If anything is unclear, refer back to the reference implementation files or ask for clarification before implementing.
