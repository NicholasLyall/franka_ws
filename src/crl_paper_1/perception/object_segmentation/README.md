# object_segmentation

Pure Python GroundingDINO + SAM2 package for 2D detection/segmentation, plus reusable depth-to-pointcloud utility functions.

## Features

- `Segmenter` class with one-time model initialization
- `segment(image, prompt)` returns all detections
- `select_best(detections)` applies max-confidence selector with threshold filtering
- `depth_to_pointcloud(depth, mask, intrinsics)` converts masked depth to Nx3 points
- `visualize_detections(...)` overlays masks/boxes/labels

## Install

```bash
cd src/crl_paper_1/perception/object_segmentation
pip install -e .
```

Install model dependencies from `src/crl_paper_1/perception/examples/requirements_segmenter.txt` and SAM2.

## Configuration

Default config: `config/default.yaml`

- Model paths must point to local files.
- Missing/invalid model files fail fast during `Segmenter` startup.

## Tests

```bash
cd src/crl_paper_1/perception/object_segmentation
pytest test/test_segmentation.py
```

Manual model test:

```bash
python test/test_offline.py --image path/to/image.jpg --prompt "red cube" --config config/default.yaml
```
