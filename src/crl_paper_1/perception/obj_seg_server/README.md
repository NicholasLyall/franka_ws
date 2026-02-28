# obj_seg_server

Flask HTTP wrapper around `object_segmentation`.

## Endpoints

- `GET /health`
- `POST /detect`

`/detect` request fields:

- `prompt`: string
- `rgb_image`: base64-encoded `uint8` bytes
- `rgb_shape`: `[H, W, C]` where `C` is 3 or 4 (BGR/BGRA)
- `depth_image`: base64-encoded `float32` bytes in meters
- `depth_shape`: `[H, W]`

Response fields:

- `success`: bool
- `pointcloud`: base64-encoded `float32` Nx3 or `null`
- `pointcloud_shape`: `[N, 3]` or `null`
- `message`: status/error message

## Run

```bash
cd src/crl_paper_1/perception/object_segmentation
pip install -e .

cd ../obj_seg_server
pip install -r requirements.txt
python obj_seg_server.py --config config/server.yaml
```

Server runs single-threaded (`threaded=False`) to avoid concurrent access to shared model state.

## Quick test

```bash
./test_server.sh
```
