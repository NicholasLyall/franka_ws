# Testing Depth/Mask Alignment Workflow

Quick guide to test if your depth images and RGB masks are properly aligned, and to extract point clouds for testing fitting algorithms.

## Quick Start

### Step 1: Get Test Data

You need:
- ✅ RGB image
- ✅ Depth image
- ✅ Mask (from segmenter)
- ✅ Camera intrinsics

```bash
# Extract depth images from bag (same way as RGB)
python extract_images_from_bag.py your_bag.db3 \
    --topic /k4a/depth_to_rgb/image_raw \
    --output data/k4a/depth_to_rgb \
    --max 5

# Extract camera intrinsics
python extract_camera_intrinsics.py \
    --bag your_bag.db3 \
    --topic /k4a/rgb/camera_info \
    --output camera_info.json
```

### Step 2: Run Segmenter to Get Mask

```bash
python test_segmenter_offline.py \
    --image data/k4a/rgb/frame0000.jpg \
    --prompt "green cube" \
    --confidence 0.3

# This creates: frame_0000_mask_0.png
```

### Step 3: Test Alignment

**Basic - Just visualize:**
```bash
python test_depth_mask_alignment.py \
    --depth data/k4a/depth_to_rgb/frame_000000_t0.png \
    --mask frame_0000_mask_0.png \
    --output alignment_test.jpg \
    --show
```

**With point cloud export:**
```bash
python test_depth_mask_alignment.py \
    --depth data/k4a/depth_to_rgb/frame_000000_t0.png \
    --mask frame0000_mask_0.png \
    --intrinsics data/k4a/depth_to_rgb/camera_info.json \
    --output overlay.jpg \
    --save-pointcloud points.ply \
    --show
```

### Step 4: Inspect Results

**Visualization (`overlay.jpg`):**
- Depth image colored by distance (blue=close, red=far)
- Green mask overlay shows where cube was detected
- Contours outline the mask

**Look for:**
- ✅ Mask should cover the cube in the depth image
- ✅ Mask edges should align with depth discontinuities
- ❌ If misaligned, you may need a transform

**Point Cloud (`points.ply`):**
- Open in MeshLab, CloudCompare, or similar
- Should show a clean point cloud

## Advanced: With Transform

If your RGB and depth frames are NOT aligned (e.g., `/k4a/rgb` vs `/k4a/depth`), you need a transform:

### Extract Transform (if available in TF)

```python
# TODO: Script to extract transform from TF tree
# For now, manually create transform.json:
{
    "transform": [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ]
}
```

### Use Transform

```bash
python test_depth_mask_alignment.py \
    --depth depth_images/frame_000000.png \
    --mask rgb_images/frame_000000_mask_0.png \
    --transform rgb_to_depth.json \
    --transform-direction rgb_to_depth \
    --output alignment_test.jpg
```


## File Summary

- `test_depth_mask_alignment.py` - Main testing script
- `extract_camera_intrinsics.py` - Get camera parameters from bag
- `extract_images_from_bag.py` - Pull images from bags
- `test_segmenter_offline.py` - Generate masks
