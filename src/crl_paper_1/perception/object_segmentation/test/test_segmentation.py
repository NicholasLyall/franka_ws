from __future__ import annotations

import tempfile
from pathlib import Path

import numpy as np
import pytest
import yaml

from object_segmentation.pointcloud_utils import CameraIntrinsics, depth_to_pointcloud
from object_segmentation.segmenter import Detection, Segmenter


class _DummyPredictor:
    def set_image(self, _image: np.ndarray) -> None:
        return


@pytest.fixture
def test_config_path(tmp_path: Path) -> Path:
    cfg = {
        "models": {
            "groundingdino_config": str(tmp_path / "gdino_cfg.py"),
            "groundingdino_weights": str(tmp_path / "gdino_weights.pth"),
            "sam2_checkpoint": str(tmp_path / "sam2.pt"),
            "sam2_model_cfg": "sam2_hiera_b+.yaml",
        },
        "detection": {
            "box_threshold": 0.35,
            "text_threshold": 0.25,
            "min_confidence": 0.5,
            "selector_strategy": "max_confidence",
            "min_mask_area": 4,
            "morphology_kernel_size": 1,
        },
    }

    for p in (
        Path(cfg["models"]["groundingdino_config"]),
        Path(cfg["models"]["groundingdino_weights"]),
        Path(cfg["models"]["sam2_checkpoint"]),
    ):
        p.write_text("placeholder", encoding="utf-8")

    config_path = tmp_path / "test_config.yaml"
    config_path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    return config_path


@pytest.fixture
def segmenter(monkeypatch: pytest.MonkeyPatch, test_config_path: Path) -> Segmenter:
    monkeypatch.setattr(Segmenter, "_initialize_models", lambda self: None)
    seg = Segmenter(config_path=str(test_config_path), device="cpu")
    seg.sam2_predictor = _DummyPredictor()
    return seg


def test_segment_validates_dtype(segmenter: Segmenter) -> None:
    image = np.zeros((10, 10, 3), dtype=np.float32)
    with pytest.raises(ValueError, match="uint8"):
        segmenter.segment(image, "cube")


def test_segment_validates_channels(segmenter: Segmenter) -> None:
    image = np.zeros((10, 10), dtype=np.uint8)
    with pytest.raises(ValueError, match="3 or 4 channels"):
        segmenter.segment(image, "cube")


def test_segment_returns_all_valid_detections(segmenter: Segmenter) -> None:
    image = np.zeros((20, 30, 3), dtype=np.uint8)

    boxes = np.array(
        [
            [0.1, 0.1, 0.5, 0.5],
            [0.2, 0.2, 0.4, 0.4],
        ],
        dtype=np.float32,
    )
    confidences = np.array([0.9, 0.2], dtype=np.float32)
    labels = ["cube", "cube"]

    segmenter._run_groundingdino = lambda _img, _prompt, _th: (boxes, confidences, labels)

    masks = [
        np.ones((20, 30), dtype=bool),
        np.pad(np.ones((2, 2), dtype=bool), ((0, 18), (0, 28))),
    ]
    call_idx = {"i": 0}

    def fake_sam2(_box: np.ndarray, _shape):
        out = masks[call_idx["i"]]
        call_idx["i"] += 1
        return out

    segmenter._run_sam2_on_box = fake_sam2

    detections = segmenter.segment(image, "cube")

    assert len(detections) == 2
    assert detections[0].bbox == (3, 2, 15, 10)
    assert detections[0].label == "cube"
    assert detections[0].confidence == pytest.approx(0.9)


def test_select_best_applies_min_confidence(segmenter: Segmenter) -> None:
    detections = [
        Detection((0, 0, 2, 2), np.ones((3, 3), dtype=bool), 0.4, "cube", 9),
        Detection((1, 1, 3, 3), np.ones((3, 3), dtype=bool), 0.8, "cube", 9),
    ]

    best = segmenter.select_best(detections)

    assert best is not None
    assert best.confidence == pytest.approx(0.8)


def test_select_best_returns_none_when_all_filtered(segmenter: Segmenter) -> None:
    detections = [
        Detection((0, 0, 2, 2), np.ones((3, 3), dtype=bool), 0.1, "cube", 9),
        Detection((1, 1, 3, 3), np.ones((3, 3), dtype=bool), 0.2, "cube", 9),
    ]

    best = segmenter.select_best(detections)

    assert best is None


def test_depth_to_pointcloud_basic_projection() -> None:
    depth = np.array(
        [
            [1.0, 2.0],
            [0.0, np.nan],
        ],
        dtype=np.float32,
    )
    mask = np.array(
        [
            [1, 0],
            [1, 1],
        ],
        dtype=np.uint8,
    )
    intrinsics = CameraIntrinsics(fx=1.0, fy=1.0, cx=0.0, cy=0.0)

    points = depth_to_pointcloud(depth, mask, intrinsics)

    assert points.shape == (1, 3)
    np.testing.assert_allclose(points[0], np.array([0.0, 0.0, 1.0], dtype=np.float32))


def test_depth_to_pointcloud_invalid_depth_data() -> None:
    depth = np.zeros((4, 4), dtype=np.float32)
    mask = np.ones((4, 4), dtype=np.uint8)
    intrinsics = CameraIntrinsics(fx=1.0, fy=1.0, cx=0.0, cy=0.0)

    with pytest.raises(ValueError, match="Invalid depth data"):
        depth_to_pointcloud(depth, mask, intrinsics)
