"""Core GroundingDINO + SAM2 segmentation pipeline."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml
from PIL import Image

import torch

from .selectors import MaxConfidenceSelector


@dataclass
class Detection:
    """Container for one segmentation result."""

    bbox: Tuple[int, int, int, int]
    mask: np.ndarray
    confidence: float
    label: str
    area: int


class Segmenter:
    """Object segmentation using GroundingDINO + SAM2."""

    def __init__(self, config_path: Optional[str] = None, device: str = 'cuda' if torch.cuda.is_available() else 'cpu'):
        self.device = device
        self.config = self._load_config(config_path)

        detection_cfg = self.config.get("detection", {})
        self.box_threshold = float(detection_cfg.get("box_threshold", 0.25))
        self.text_threshold = float(detection_cfg.get("text_threshold", 0.25))
        self.min_mask_area = int(detection_cfg.get("min_mask_area", 100))
        self.morphology_kernel_size = int(detection_cfg.get("morphology_kernel_size", 5))

        selector_strategy = str(detection_cfg.get("selector_strategy", "max_confidence")).strip()
        min_confidence = float(detection_cfg.get("min_confidence", 0.3))
        if selector_strategy != "max_confidence":
            raise ValueError(f"Unsupported selector strategy: {selector_strategy}")
        self.selector = MaxConfidenceSelector(min_confidence=min_confidence)

        self.groundingdino_model = None
        self.sam2_predictor = None
        self._initialize_models()

    def segment(self, image: np.ndarray, prompt: str) -> List[Detection]:
        """Detect and segment all objects matching prompt."""
        if image.dtype != np.uint8:
            raise ValueError(f"Image must be uint8, got {image.dtype}")
        if image.ndim != 3 or image.shape[2] not in (3, 4):
            raise ValueError(f"Image must have 3 or 4 channels, got shape {image.shape}")
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("Prompt must be a non-empty string")

        bgr_image = image[:, :, :3] if image.shape[2] == 4 else image
        rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)

        boxes, confidences, labels = self._run_groundingdino(
            rgb_image,
            prompt,
            self.box_threshold,
        )
        if len(boxes) == 0:
            return []

        detections: List[Detection] = []
        self.sam2_predictor.set_image(rgb_image)

        for box, confidence, label in zip(boxes, confidences, labels):
            mask = self._run_sam2_on_box(box, rgb_image.shape[:2])
            processed_mask = self._post_process_mask(
                mask,
                min_area=self.min_mask_area,
                morphology_kernel_size=self.morphology_kernel_size,
            )
            if processed_mask is None:
                continue

            h, w = bgr_image.shape[:2]
            x1, y1, x2, y2 = box
            bbox_pixels = (
                int(x1 * w),
                int(y1 * h),
                int(x2 * w),
                int(y2 * h),
            )

            detections.append(
                Detection(
                    bbox=bbox_pixels,
                    mask=processed_mask,
                    confidence=float(confidence),
                    label=str(label),
                    area=int(processed_mask.sum()),
                )
            )

        return detections

    def select_best(self, detections: List[Detection]) -> Optional[Detection]:
        """Apply configured selector strategy and thresholds."""
        return self.selector.select(detections)

    def _initialize_models(self) -> None:
        """Load GroundingDINO and SAM2 once during startup."""
        models_cfg = self.config.get("models", {})
        gdino_config = models_cfg.get("groundingdino_config")
        gdino_weights = models_cfg.get("groundingdino_weights")
        sam2_checkpoint = models_cfg.get("sam2_checkpoint")
        sam2_model_cfg = models_cfg.get("sam2_model_cfg")

        if not sam2_model_cfg:
            raise ValueError("Missing required config: models.sam2_model_cfg")

        gdino_config = self._require_existing_path(gdino_config, "models.groundingdino_config")
        gdino_weights = self._require_existing_path(gdino_weights, "models.groundingdino_weights")
        sam2_checkpoint = self._require_existing_path(sam2_checkpoint, "models.sam2_checkpoint")

        self.groundingdino_model = self._load_groundingdino(gdino_config, gdino_weights)
        self.sam2_predictor = self._load_sam2(sam2_checkpoint, str(sam2_model_cfg))

    @staticmethod
    def _default_config_path() -> Path:
        return Path(__file__).resolve().parents[1] / "config" / "default.yaml"

    def _load_config(self, config_path: Optional[str]) -> Dict[str, Any]:
        cfg_path = Path(config_path) if config_path else self._default_config_path()
        if not cfg_path.exists():
            raise FileNotFoundError(f"Configuration file not found: {cfg_path}")

        try:
            with cfg_path.open("r", encoding="utf-8") as f:
                config = yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ValueError(f"Invalid config file: {cfg_path}: {exc}") from exc

        if not isinstance(config, dict):
            raise ValueError(f"Invalid config file: expected dict at root: {cfg_path}")

        if "models" not in config or "detection" not in config:
            raise ValueError("Invalid config file: missing 'models' or 'detection' section")

        return config

    @staticmethod
    def _require_existing_path(path_value: Optional[str], key_name: str) -> str:
        if not path_value:
            raise ValueError(f"Missing required config: {key_name}")
        path = Path(path_value)
        if not path.exists():
            raise FileNotFoundError(f"Configured path does not exist for {key_name}: {path}")
        return str(path)

    def _load_groundingdino(self, config_path: str, checkpoint_path: str):
        """Load GroundingDINO model."""
        try:
            from groundingdino.util.inference import load_model as load_gdino_model

            model = load_gdino_model(config_path, checkpoint_path)
            model = model.to(self.device)
            model.eval()
            return model
        except ImportError as exc:
            raise ImportError(
                "GroundingDINO is not installed. Install dependencies from requirements_segmenter.txt."
            ) from exc
        except Exception as exc:
            raise RuntimeError(f"Failed to load GroundingDINO: {exc}") from exc

    def _load_sam2(self, checkpoint_path: str, model_cfg: str):
        """Load SAM2 image predictor."""
        try:
            from sam2.build_sam import build_sam2
            from sam2.sam2_image_predictor import SAM2ImagePredictor

            model = build_sam2(model_cfg, checkpoint_path, device=self.device)
            return SAM2ImagePredictor(model)
        except ImportError as exc:
            raise ImportError(
                "SAM2 is not installed. Install with: pip install git+https://github.com/facebookresearch/segment-anything-2.git"
            ) from exc
        except Exception as exc:
            raise RuntimeError(f"Failed to load SAM2: {exc}") from exc

    @staticmethod
    def _cxcywh_to_xyxy(boxes: np.ndarray) -> np.ndarray:
        """Convert normalized boxes from center format to corner format."""
        cx = boxes[:, 0]
        cy = boxes[:, 1]
        w = boxes[:, 2]
        h = boxes[:, 3]
        x1 = cx - w / 2.0
        y1 = cy - h / 2.0
        x2 = cx + w / 2.0
        y2 = cy + h / 2.0
        xyxy = np.stack([x1, y1, x2, y2], axis=1)
        return np.clip(xyxy, 0.0, 1.0)

    def _run_groundingdino(
        self,
        image_rgb: np.ndarray,
        text_prompt: str,
        box_threshold: float,
    ) -> Tuple[np.ndarray, np.ndarray, List[str]]:
        """Run GroundingDINO and return normalized XYXY boxes."""
        from groundingdino.util.inference import predict
        import torch
        from torchvision import transforms as T

        image_pil = Image.fromarray(image_rgb)
        transform = T.Compose(
            [
                T.ToTensor(),
                T.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
            ]
        )
        image_tensor = transform(image_pil)

        boxes, confidences, phrases = predict(
            model=self.groundingdino_model,
            image=image_tensor,
            caption=text_prompt,
            box_threshold=box_threshold,
            text_threshold=self.text_threshold,
            device=self.device,
        )

        if torch.is_tensor(boxes):
            boxes = boxes.detach().cpu().numpy()
        if torch.is_tensor(confidences):
            confidences = confidences.detach().cpu().numpy()

        if boxes is None or len(boxes) == 0:
            return (
                np.zeros((0, 4), dtype=np.float32),
                np.zeros((0,), dtype=np.float32),
                [],
            )

        boxes = self._cxcywh_to_xyxy(np.asarray(boxes, dtype=np.float32))
        confidences = np.asarray(confidences, dtype=np.float32)
        return boxes, confidences, list(phrases)

    def _run_sam2_on_box(self, box: np.ndarray, image_shape: Tuple[int, int]) -> np.ndarray:
        """Run SAM2 predictor for one normalized box."""
        h, w = image_shape
        box_pixels = np.array(
            [
                box[0] * w,
                box[1] * h,
                box[2] * w,
                box[3] * h,
            ],
            dtype=np.float32,
        )

        masks, _scores, _logits = self.sam2_predictor.predict(
            point_coords=None,
            point_labels=None,
            box=box_pixels[None, :],
            multimask_output=False,
        )
        return np.asarray(masks[0], dtype=bool)

    @staticmethod
    def _post_process_mask(
        mask: np.ndarray,
        min_area: int = 100,
        morphology_kernel_size: int = 5,
    ) -> Optional[np.ndarray]:
        """Clean mask and reject tiny regions."""
        mask_uint8 = (mask > 0).astype(np.uint8) * 255
        kernel = np.ones((morphology_kernel_size, morphology_kernel_size), np.uint8)
        mask_uint8 = cv2.morphologyEx(mask_uint8, cv2.MORPH_CLOSE, kernel)
        mask_uint8 = cv2.morphologyEx(mask_uint8, cv2.MORPH_OPEN, kernel)

        if int(mask_uint8.sum() / 255) < min_area:
            return None
        return mask_uint8 > 0
