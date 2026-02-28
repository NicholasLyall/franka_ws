# obj_seg_client

Pure Python HTTP client for `obj_seg_server`.

## Install (pip)

```bash
cd src/crl_paper_1/perception/obj_seg_client
pip install -e .
```

## Install (ROS2/colcon)

`obj_seg_client` is also packaged as `ament_python` so ROS2 packages can depend on it.

```bash
cd /path/to/franka_kinect_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select obj_seg_client
source install/setup.bash
```

## Usage

```python
from obj_seg_client import SegmentationClient

client = SegmentationClient("http://localhost:5000")
success, pointcloud, message = client.detect_object("red cube", rgb_bgr_uint8, depth_float32_m)
```

The client accepts:

- `rgb_image`: `uint8` with shape `(H, W, 3|4)`; BGRA alpha is dropped.
- `depth_image`: `(H, W)` with `float32` meters preferred. `uint16` is converted from mm to meters.

## Manual tests

```bash
python test/test_client.py --server http://localhost:5000 --image rgb.jpg --depth depth.png --prompt "cube"
python test/test_offline_client.py --rgb rgb.jpg --depth depth.png --prompt "cube" --output result.ply
```
