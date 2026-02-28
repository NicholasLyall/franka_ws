# View Cube from PLY

## Usage

Export Your cropped ply with mostly cube points:
```bash
export PLY=your_cube_points.ply
```

View Cube (First Plane Stratagy)
```bash
python view_cube_from_ply.py $PLY
```

View cube on full scene point cloud
```bash
python view_cube_from_ply.py $PLY --scene_ply_path /path/to/scene.ply
```
