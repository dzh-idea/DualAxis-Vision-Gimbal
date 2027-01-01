"""BGR -> target measurements. Timestamps are monotonic capture seconds."""
import math
from typing import NamedTuple, Optional, Tuple

import cv2
import numpy as np

Point = Tuple[float, float]


class Measurement(NamedTuple):
    timestamp_s: float
    raw_px: Optional[Point]       # For measurement logs, before smoothing.
    filtered_px: Optional[Point]  # Never extrapolated over a missed frame.
    area_px: int
    confidence: float = 0.0

    @property
    def valid(self):
        return self.raw_px is not None and self.filtered_px is not None


class BlobTracker:
    """Track one color marker per instance. Coordinates start at the top left."""
    _hues = {"red": ((0, 10), (170, 179)), "green": ((35, 85),)}

    def __init__(self, color="red", min_area_px=250, gate_px=65.0,
                 hold_s=0.25, tau_s=0.045, min_confidence=0.0):
        if color not in self._hues:
            raise ValueError("color must be red or green")
        if not all(math.isfinite(x) and x > 0 for x in (min_area_px, gate_px, hold_s, tau_s)):
            raise ValueError("area, gate, hold and filter time must be finite and positive")
        self.hues, self.min_area = self._hues[color], min_area_px
        self.min_sat = 80 if color == "green" else 110
        if not 0 <= min_confidence <= 1:
            raise ValueError("confidence threshold must be in [0, 1]")
        self.threshold = min_confidence
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self.gate, self.hold, self.tau = gate_px, hold_s, tau_s
        self._last_frame = self._last_seen = -math.inf
        self._raw = self._filtered = self._shape = self._area = None

    def _blobs(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(frame.shape[:2], dtype=np.uint8)
        for start, end in self.hues:
            mask |= cv2.inRange(hsv, (start, self.min_sat, 65), (end, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        count, _, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, count):  # Component 0 is the background.
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area >= self.min_area:
                w, h = map(int, stats[i, 2:4])
                # Compact, well-resolved blobs only. A quality score, not a probability.
                quality = min(1., area / (1.25 * self.min_area)) * min(w, h) / max(w, h)
                yield area, (float(centers[i, 0]), float(centers[i, 1])), quality

    def update(self, frame_bgr, timestamp_s):
        """Return one measurement, including invalid records on loss or bad timing."""
        t = float(timestamp_s)
        missing = Measurement(t, None, None, 0)
        if not math.isfinite(t) or t <= self._last_frame:
            return missing
        self._last_frame = t
        if frame_bgr is None or frame_bgr.size == 0:
            return missing
        if frame_bgr.dtype != np.uint8 or frame_bgr.ndim != 3 or frame_bgr.shape[2] != 3:
            raise ValueError("expected H x W x 3 uint8 BGR")
        dt = t - self._last_seen
        if dt > self.hold or frame_bgr.shape != self._shape:
            self._raw = self._filtered = self._area = None
        self._shape = frame_bgr.shape
        blobs = list(self._blobs(frame_bgr))
        if not blobs:
            return missing
        candidates = [b for b in blobs if b[2] >= self.threshold]
        if not candidates:
            area, point, confidence = max(blobs, key=lambda b: b[0])
            return Measurement(t, point, None, area, confidence)
        if self._raw is None:
            # No motion history. Two similarly prominent markers provide no
            # defensible identity, so do not lock by component enumeration order.
            candidates.sort(key=lambda b: b[0], reverse=True)
            area, point, confidence = candidates[0]
            if len(candidates) > 1 and candidates[1][0] >= .9 * area:
                return missing
            filtered = point
        else:
            # Use scale continuity as well as displacement on reappearance.
            # A tie is a missing observation and must not advance the filter.
            matches = []
            for blob in candidates:
                x, y = blob[1]
                distance = math.hypot(x - self._raw[0], y - self._raw[1])
                if distance <= self.gate:
                    cost = distance / self.gate + .75 * abs(math.log(blob[0] / self._area))
                    matches.append((cost, blob))
            matches.sort(key=lambda candidate: candidate[0])
            if not matches or (len(matches) > 1 and matches[1][0] - matches[0][0] < .12):
                return missing
            area, point, confidence = matches[0][1]
            if self._filtered is None:
                raise RuntimeError("Tracker lost filter state during association")
            alpha = -math.expm1(-dt / self.tau)
            filtered = tuple(a + alpha * (b - a) for a, b in zip(self._filtered, point))
        self._raw, self._filtered, self._area, self._last_seen = point, filtered, area, t
        return Measurement(t, point, self._filtered, area, confidence)
