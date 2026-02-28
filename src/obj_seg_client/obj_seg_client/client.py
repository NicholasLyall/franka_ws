"""HTTP client for obj_seg_server."""

from __future__ import annotations

import base64
from typing import Optional, Tuple

import numpy as np
import requests


class SegmentationClient:
    """Pure-Python client for object segmentation server."""

    def __init__(self, server_url: str = "http://localhost:5000", timeout: float = 30.0):
        self.server_url = server_url.rstrip("/")
        self.timeout = float(timeout)

    def health_check(self) -> bool:
        """Return True when server reports ready and model_loaded."""
        try:
            response = requests.get(f"{self.server_url}/health", timeout=5.0)
            if response.status_code != 200:
                return False
            data = response.json()
            return bool(data.get("status") == "ready" and data.get("model_loaded", False))
        except Exception:
            return False

    def detect_object(
        self,
        prompt: str,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
    ) -> Tuple[bool, Optional[np.ndarray], str]:
        """Send detection request and return `(success, pointcloud, message)`."""
        try:
            if rgb_image.ndim != 3 or rgb_image.shape[2] not in (3, 4):
                return False, None, f"Invalid RGB image shape: {rgb_image.shape}"
            if rgb_image.dtype != np.uint8:
                return False, None, f"RGB image must be uint8, got {rgb_image.dtype}"

            # Canonical contract: server expects BGR uint8.
            rgb_bgr = rgb_image[:, :, :3] if rgb_image.shape[2] == 4 else rgb_image

            if depth_image.ndim != 2:
                return False, None, f"Invalid depth image shape: {depth_image.shape}"

            # Client normalizes depth to float32 meters before transmission.
            if depth_image.dtype == np.uint16:
                depth_m = depth_image.astype(np.float32) / 1000.0
            elif depth_image.dtype == np.float32:
                depth_m = depth_image
            else:
                depth_m = depth_image.astype(np.float32)

            request_data = {
                "prompt": prompt,
                "rgb_image": base64.b64encode(rgb_bgr.tobytes()).decode("utf-8"),
                "rgb_shape": list(rgb_bgr.shape),
                "depth_image": base64.b64encode(depth_m.tobytes()).decode("utf-8"),
                "depth_shape": list(depth_m.shape),
            }

            response = requests.post(
                f"{self.server_url}/detect",
                json=request_data,
                timeout=self.timeout,
            )

            if response.status_code != 200:
                try:
                    data = response.json()
                    message = data.get("message", f"Server returned {response.status_code}")
                except Exception:
                    message = f"Server returned {response.status_code}"
                return False, None, message

            data = response.json()
            if not data.get("success", False):
                return False, None, str(data.get("message", "Unknown failure"))

            pc_bytes = base64.b64decode(data["pointcloud"])
            pc_shape = tuple(data["pointcloud_shape"])
            pointcloud = np.frombuffer(pc_bytes, dtype=np.float32).reshape(pc_shape)
            return True, pointcloud, str(data.get("message", "Success"))

        except requests.Timeout:
            return False, None, f"Request timeout after {self.timeout}s"
        except requests.ConnectionError:
            return False, None, f"Could not connect to server at {self.server_url}"
        except Exception as exc:
            return False, None, f"Client error: {exc}"
