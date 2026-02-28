"""Detection selection strategies."""

from __future__ import annotations

from typing import TYPE_CHECKING, List, Optional

if TYPE_CHECKING:
    from .segmenter import Detection


class MaxConfidenceSelector:
    """Select the highest-confidence detection above a configured threshold."""

    def __init__(self, min_confidence: float = 0.5):
        self.min_confidence = float(min_confidence)

    def select(self, detections: List["Detection"]) -> Optional["Detection"]:
        """Return the highest-confidence detection, or None if all are filtered out."""
        filtered = [d for d in detections if float(d.confidence) >= self.min_confidence]
        if not filtered:
            return None
        return max(filtered, key=lambda d: float(d.confidence))
