"""Visualization helpers for segmentation output."""

from __future__ import annotations

from typing import List, Tuple

import cv2
import numpy as np

from .segmenter import Detection


def visualize_detections(
    image: np.ndarray,
    detections: List[Detection],
    alpha: float = 0.5,
    show_boxes: bool = True,
    show_labels: bool = True,
) -> np.ndarray:
    """Overlay masks, boxes, and labels on an image and return a BGR image."""
    if image.ndim != 3 or image.shape[2] not in (3, 4):
        raise ValueError(f"Image must be HxWx3 or HxWx4, got {image.shape}")
    if image.dtype != np.uint8:
        raise ValueError(f"Image must be uint8, got {image.dtype}")

    vis = image[:, :, :3].copy() if image.shape[2] == 4 else image.copy()
    colors = _generate_colors(len(detections))

    for detection, color in zip(detections, colors):
        mask = detection.mask.astype(bool)

        overlay = np.zeros_like(vis)
        overlay[mask] = color
        vis = cv2.addWeighted(vis, 1.0, overlay, alpha, 0)

        if show_boxes:
            x1, y1, x2, y2 = detection.bbox
            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)

        if show_labels:
            x1, y1, _x2, _y2 = detection.bbox
            text = f"{detection.label}: {detection.confidence:.2f}"
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
            cv2.rectangle(vis, (x1, max(0, y1 - th - 10)), (x1 + tw, y1), color, -1)
            cv2.putText(
                vis,
                text,
                (x1, max(0, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2,
            )

    return vis


def _generate_colors(n: int) -> List[Tuple[int, int, int]]:
    colors: List[Tuple[int, int, int]] = []
    for i in range(max(n, 1)):
        hue = int(180 * i / max(n, 1))
        hsv = np.uint8([[[hue, 255, 255]]])
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0]
        colors.append((int(bgr[0]), int(bgr[1]), int(bgr[2])))
    return colors[:n]
