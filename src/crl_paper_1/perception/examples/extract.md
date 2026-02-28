## How to use the extractors
```bash
  python extract_images_from_bag.py bag.db3 --list-topics

  python extract_images_from_bag.py bag.db3 --topic /k4a/rgb/image_raw --output out/rgb --max 1

  python extract_images_from_bag.py bag.db3 --topic /k4a/depth_to_rgb/image_raw --output out/depth_to_rgb --max 1

  python extract_images_from_bag.py bag.db3 --topic /k4a/depth_to_rgb/image_raw --output out/depth_to_rgb --max 1 --depth-format npy
```

### Get Topics

Export Your Bag:
```bash
export BAG=your_bag.db3
```

Get Topic List:
```bash
python extract_images_from_bag.py $BAG --list-topics
```

### RGB

Export Your Bag:
```bash
export BAG=your_bag.db3
```

Get RGB Images:
```bash
python extract_images_from_bag.py $BAG \
  --topic /k4a/rgb/image_raw \
  --output out/rgb \
  --max 1
```

### Depth (recommended): save as uint16 PNG (mm)

Export Your Bag:
```bash
export BAG=your_bag.db3
```

Save as uint16 PNG (mm):
```bash
python extract_images_from_bag.py $BAG \
  --topic /k4a/depth/image_raw \
  --output out/depth_raw \
  --max 1
```

### Aligned depth (/rgb_to_depth)

Export Your Bag:
```bash
export BAG=your_bag.db3
```

```bash
python extract_images_from_bag.py $BAG \
  --topic /k4a/rgb_to_depth/image_raw \
  --output out/depth_rgb_to_depth \
  --max 1
```

### If your `32FC1` is meters (common)

Export Your Bag:
```bash
export BAG=your_bag.db3
```

The extractor converts meters→mm automatically for `32FC1` when saving PNG. If yours is **already mm but stored as float**, you can change the scale:
```bash
python extract_images_from_bag.py $BAG \
  --topic /k4a/depth/image_raw \
  --output out/depth_raw \
  --max 1 \
  --depth-m-to-mm 1.0
```

### If you want “no information loss”

Export Your Bag:
```bash
export BAG=your_bag.db3
```

Save in npy format:
```bash
python extract_images_from_bag.py $BAG \
  --topic /k4a/depth/image_raw \
  --output out/depth_raw \
  --max 1 \
  --depth-format npy
```

### Extract Camera Info (Intrinsics)

Export Your Bag:
```bash
export BAG=your_bag.db3
```

```bash
python extract_camera_intrinsics.py --bag $BAG --topic /k4a/rgb/camera_info --output camera.json
```

```bash
python extract_camera_intrinsics.py --bag $BAG --topic /k4a/depth/camera_info --output camera.json
```

```bash
python extract_camera_intrinsics.py --bag $BAG --topic /k4a/depth_to_rgb/camera_info --output camera.json
```

### Extract Point Cloud

Export Your Bag:
```bash
export BAG=your_bag.db3
```

Extract Points
```bash
python extract_pointclouds_from_ros2_bag.py $BAG --topic /k4a/points2 --out out_ply --max 1
```

---

