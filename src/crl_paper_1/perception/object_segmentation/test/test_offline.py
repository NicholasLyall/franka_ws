"""Manual end-to-end test for object_segmentation."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from object_segmentation import Segmenter, visualize_detections


def main() -> int:
    parser = argparse.ArgumentParser(description="Manual object_segmentation test")
    parser.add_argument("--image", required=True, help="Path to input image")
    parser.add_argument("--prompt", default="cube", help="Detection prompt")
    parser.add_argument("--config", default=None, help="Path to object_segmentation YAML config")
    parser.add_argument("--device", default="cuda", help="cuda or cpu")
    parser.add_argument("--save", default=None, help="Optional output image path")
    parser.add_argument("--no-display", action="store_true", help="Disable cv2.imshow")
    args = parser.parse_args()

    image = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if image is None:
        print(f"ERROR: Could not read image: {args.image}")
        return 1

    segmenter = Segmenter(config_path=args.config, device=args.device)
    detections = segmenter.segment(image, args.prompt)

    print(f"Detections: {len(detections)}")
    for i, det in enumerate(detections, start=1):
        print(
            f"{i}. label={det.label}, confidence={det.confidence:.3f}, "
            f"bbox={det.bbox}, area={det.area}"
        )

    if detections:
        best = segmenter.select_best(detections)
        if best is not None:
            print(f"Best detection: {best.label} ({best.confidence:.3f})")

        vis = visualize_detections(image, detections)
        if args.save:
            cv2.imwrite(args.save, vis)
            print(f"Saved: {args.save}")

        if not args.no_display:
            cv2.imshow("object_segmentation", vis)
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        for idx, det in enumerate(detections):
            mask_path = f"{Path(args.image).stem}_mask_{idx}.png"
            cv2.imwrite(mask_path, det.mask.astype(np.uint8) * 255)
            print(f"Saved: {mask_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
