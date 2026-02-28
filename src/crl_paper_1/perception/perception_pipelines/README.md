# perception_pipelines

Pure Python pipeline package for extracting higher-level perception results from pointcloud data.

## Included pipeline

- `CubePipeline` using `CubeFromFirstPlaneStrategy`

## Usage

```python
from perception_pipelines import CubeFromFirstPlaneStrategy, CubePipeline

strategy = CubeFromFirstPlaneStrategy(cube_size=0.04)
pipeline = CubePipeline(strategy)
success, cube, message = pipeline.run(points_float32)
```

Input must be an `(N, 3)` `float32` numpy array.
