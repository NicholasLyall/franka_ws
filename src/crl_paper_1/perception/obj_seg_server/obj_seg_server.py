"""Flask server wrapping object_segmentation."""

from __future__ import annotations

import argparse
import base64
from pathlib import Path
from typing import Any, Dict, Tuple

import numpy as np
import yaml
from flask import Flask, jsonify, request

from object_segmentation import CameraIntrinsics, Segmenter
from object_segmentation.pointcloud_utils import depth_to_pointcloud

app = Flask(__name__)

segmenter: Segmenter | None = None
camera_intrinsics: CameraIntrinsics | None = None


def load_config(config_path: str) -> Dict[str, Any]:
    """Load and validate server configuration."""
    cfg_path = Path(config_path)
    if not cfg_path.exists():
        raise FileNotFoundError(f"Server config not found: {cfg_path}")

    with cfg_path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f)

    if not isinstance(config, dict):
        raise ValueError("Invalid server config: root must be a mapping")

    for key in ("server", "camera"):
        if key not in config:
            raise ValueError(f"Invalid server config: missing '{key}' section")

    server_cfg = config["server"]
    camera_cfg = config["camera"]

    if "host" not in server_cfg or "port" not in server_cfg:
        raise ValueError("Invalid server config: server.host and server.port are required")

    for key in ("fx", "fy", "cx", "cy"):
        if key not in camera_cfg:
            raise ValueError(f"Invalid server config: camera.{key} is required")

    return config


def encode_array(arr: np.ndarray) -> str:
    """Encode numpy array to base64 string."""
    return base64.b64encode(arr.tobytes()).decode("utf-8")


def decode_array(data: str, shape: Tuple[int, ...], dtype: np.dtype) -> np.ndarray:
    """Decode base64 string to numpy array with a known shape and dtype."""
    raw = base64.b64decode(data)
    return np.frombuffer(raw, dtype=dtype).reshape(shape)


@app.route("/health", methods=["GET"])
def health_check():
    """Health endpoint for readiness checks."""
    return jsonify({"status": "ready", "model_loaded": segmenter is not None})


@app.route("/detect", methods=["POST"])
def detect():
    """Detect and return a masked pointcloud using the configured pipeline."""
    try:
        if segmenter is None or camera_intrinsics is None:
            return (
                jsonify(
                    {
                        "success": False,
                        "pointcloud": None,
                        "pointcloud_shape": None,
                        "message": "Server error: Segmenter is not initialized",
                    }
                ),
                500,
            )

        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            return (
                jsonify(
                    {
                        "success": False,
                        "pointcloud": None,
                        "pointcloud_shape": None,
                        "message": "Missing required field: request JSON body",
                    }
                ),
                400,
            )

        prompt = data["prompt"]

        rgb_shape = tuple(data["rgb_shape"])
        rgb_image = decode_array(data["rgb_image"], rgb_shape, np.uint8)
        if rgb_image.ndim != 3 or rgb_image.shape[2] not in (3, 4):
            raise ValueError(f"RGB image must be HxWx3 or HxWx4 uint8, got shape {rgb_image.shape}")
        if rgb_image.shape[2] == 4:
            rgb_image = rgb_image[:, :, :3]

        depth_shape = tuple(data["depth_shape"])
        depth_image = decode_array(data["depth_image"], depth_shape, np.float32)

        detections = segmenter.segment(rgb_image, prompt)
        if len(detections) == 0:
            return jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": f"No objects detected matching '{prompt}'",
                }
            )

        detection = segmenter.select_best(detections)
        if detection is None:
            return jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": "All detections filtered by selection strategy",
                }
            )

        try:
            pointcloud = depth_to_pointcloud(depth_image, detection.mask, camera_intrinsics)
        except ValueError as exc:
            message = str(exc)
            if message.startswith("Invalid depth data"):
                return jsonify(
                    {
                        "success": False,
                        "pointcloud": None,
                        "pointcloud_shape": None,
                        "message": message,
                    }
                )
            raise

        if len(pointcloud) == 0:
            return jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": "No valid points in point cloud",
                }
            )

        return jsonify(
            {
                "success": True,
                "pointcloud": encode_array(pointcloud.astype(np.float32, copy=False)),
                "pointcloud_shape": list(pointcloud.shape),
                "message": f"Detected '{detection.label}'",
            }
        )

    except KeyError as exc:
        return (
            jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": f"Missing required field: {exc}",
                }
            ),
            400,
        )
    except ValueError as exc:
        return (
            jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": str(exc),
                }
            ),
            400,
        )
    except Exception as exc:
        return (
            jsonify(
                {
                    "success": False,
                    "pointcloud": None,
                    "pointcloud_shape": None,
                    "message": f"Server error: {exc}",
                }
            ),
            500,
        )


def main() -> None:
    """Command-line entrypoint."""
    parser = argparse.ArgumentParser(description="Object segmentation server")
    parser.add_argument("--config", default="config/server.yaml", help="Server config path")
    parser.add_argument("--host", default=None, help="Override host")
    parser.add_argument("--port", type=int, default=None, help="Override port")
    args = parser.parse_args()

    global segmenter, camera_intrinsics

    config = load_config(args.config)
    segmenter = Segmenter(
        config_path=config.get("object_segmentation_config"),
        device=config.get("device", "cuda"),
    )

    cam_cfg = config["camera"]
    camera_intrinsics = CameraIntrinsics(
        fx=float(cam_cfg["fx"]),
        fy=float(cam_cfg["fy"]),
        cx=float(cam_cfg["cx"]),
        cy=float(cam_cfg["cy"]),
    )

    host = args.host or config["server"]["host"]
    port = args.port or int(config["server"]["port"])

    print("Object segmentation server starting...")
    print(f"  Device: {config.get('device', 'cuda')}")
    print(f"  Listening on: http://{host}:{port}")

    app.run(host=host, port=port, debug=False, threaded=False, use_reloader=False)


if __name__ == "__main__":
    main()
