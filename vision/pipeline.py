"""Turn a single captured frame into a measurement and a local LOS correction."""
import json
import math
from pathlib import Path
from time import monotonic

import cv2
import numpy as np

from .tracker import BlobTracker
from .wire import finite_number, frame_number


def _numeric_calibration(values):
    # NumPy normally coerces mixed lists such as [True, 0.0] to floats.
    raw = np.asarray(values, dtype=object)
    if not all(finite_number(x) for x in raw.flat):
        raise ValueError("Expected finite numeric calibration coefficients")
    return raw.astype(np.float64)


class Camera:
    """Calibrated pinhole and local angular mapping in [right, up] convention."""

    def __init__(self, width, height, K, distortion, axis_map=None, synthetic=False):
        if any(isinstance(v, bool) or not isinstance(v, (int, np.integer)) for v in (width, height)):
            raise ValueError("Calibration size must use integer pixels")
        self.size = (int(width), int(height))
        self.K = _numeric_calibration(K)
        self.dist = _numeric_calibration(distortion).reshape(-1)
        self.synthetic = synthetic
        self.axis = None if axis_map is None else _numeric_calibration(axis_map)
        if (min(self.size) <= 0 or self.K.shape != (3, 3)
                or not np.isfinite(self.K).all()
                or min(self.K[0, 0], self.K[1, 1]) <= 0
                or not np.allclose([self.K[0, 1], self.K[1, 0]], 0.)
                or not np.allclose(self.K[2], [0, 0, 1])
                or self.dist.size not in (4, 5, 8, 12, 14)
                or not np.isfinite(self.dist).all()):
            raise ValueError("Invalid intrinsics or distortion")
        if self.axis is not None:
            if (self.axis.shape != (2, 2) or not np.isfinite(self.axis).all()
                    or np.linalg.cond(self.axis) > 2
                    or not np.all((np.linalg.norm(self.axis, axis=1) >= 0.5) &
                                  (np.linalg.norm(self.axis, axis=1) <= 2))):
                raise ValueError("Invalid or poorly conditioned axis mapping")

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(d, dict) or d.get("source") != "calibrated":
            raise ValueError("Real camera and replay require measured intrinsics")
        try:
            return cls(d["width"], d["height"], d["K"], d["distortion"], d.get("axis_map"))
        except (KeyError, TypeError, OverflowError, np.linalg.LinAlgError) as exc:
            raise ValueError("Incomplete or invalid camera calibration") from exc

    def angles(self, points):
        points = np.asarray(points, dtype=np.float64).reshape(-1, 1, 2)
        x, y = cv2.undistortPoints(points, self.K, self.dist).reshape(-1, 2).T
        return np.degrees(np.column_stack((np.arctan(x), np.arctan2(-y, np.hypot(1, x)))))

    def correction(self, aim, point):
        base, target = self.angles([aim, point])
        return self.axis @ (target - base)


class Pipeline:
    """Detector injection contract: update(bgr, t) -> tracker.Measurement."""

    def __init__(self, width, height, camera=None, aim=None, color="red",
                 min_area=250, gate_px=65., hold_s=.25, tau_s=.045,
                 confidence=.60, max_age_s=.12, detector=None):
        self.width, self.height = width, height
        self.aim = (width / 2., height / 2.) if aim is None else tuple(aim)
        if not (0 <= self.aim[0] < width and 0 <= self.aim[1] < height):
            raise ValueError("Aim point outside image")
        if camera and camera.size != (width, height):
            raise ValueError("Calibration must match the requested resolution")
        if not (0 <= confidence <= 1 and 0 < max_age_s <= .12):
            raise ValueError("Invalid quality threshold or expiry")
        self.camera, self.confidence, self.max_age = camera, confidence, max_age_s
        self.tracker = detector or BlobTracker(
            color, min_area, gate_px, hold_s, tau_s, min_confidence=confidence)
        self.last_id, self.last_s = -1, -math.inf

    @classmethod
    def synthetic(cls, width=640, height=480, fx=500., fy=500., color="red", **kwargs):
        K = [[fx, 0, width / 2], [0, fy, height / 2], [0, 0, 1]]
        camera = Camera(width, height, K, [0.] * 5, np.eye(2), synthetic=True)
        return cls(width, height, camera=camera, color=color, **kwargs)

    def process(self, frame_bgr, frame_id, capture_s, now_s=None, scene_s=None):
        """One row per capture. Optional now_s is for deterministic replay/tests."""
        frame_id = frame_number(frame_id)
        start = monotonic() if now_s is None else now_s
        raw = filtered = (None, None)
        confidence, reason = 0., "ok"
        delta: tuple[float | None, float | None] = (None, None)
        if (not all(map(finite_number, (capture_s, start))) or capture_s > start
                or (scene_s is not None and not finite_number(scene_s))):
            reason = "bad_time"
        elif frame_id <= self.last_id or capture_s <= self.last_s:
            reason = "out_of_order"
        else:
            self.last_id, self.last_s = frame_id, capture_s
            if start - capture_s > self.max_age:
                reason = "expired"
            elif frame_bgr is None or frame_bgr.size == 0:
                reason = "no_frame"
            elif frame_bgr.shape[:2] != (self.height, self.width):
                raise ValueError("Capture resolution differs from calibration/CLI")
            else:
                # File replay can be faster than its media clock.
                m = self.tracker.update(frame_bgr, capture_s if scene_s is None else scene_s)
                confidence = m.confidence
                if m.raw_px is None:
                    reason = "missing"
                else:
                    raw = m.raw_px
                    if (not finite_number(confidence) or not self.confidence <= confidence <= 1.
                            or m.filtered_px is None):
                        reason = "low_confidence"
                    else:
                        filtered = m.filtered_px
                        if self.camera is None or self.camera.axis is None:
                            reason = "pixel_only"
                        else:
                            yaw, pitch = self.camera.correction(self.aim, filtered)
                            correction = float(yaw), float(pitch)
                            delta = correction
                            if not all(map(math.isfinite, correction)):
                                reason = "bad_projection"
                            elif max(map(abs, correction)) > 60.:
                                reason = "outside_mcu_range"

        def offsets(point):
            return tuple(p - a if p is not None else None for p, a in zip(point, self.aim))

        end = monotonic() if now_s is None else now_s
        age = end - capture_s if finite_number(end) and finite_number(capture_s) else math.nan
        if age > self.max_age and reason != "out_of_order":
            reason = "expired"
        valid = int(reason == "ok")
        du, dv = offsets(raw)
        fu, fv = offsets(filtered)
        return dict(frame_id=frame_id, capture_s=capture_s, processed_s=end,
                    width=self.width, height=self.height, aim_u=self.aim[0], aim_v=self.aim[1],
                    raw_u=raw[0], raw_v=raw[1], filtered_u=filtered[0], filtered_v=filtered[1],
                    du=du, dv=dv, filtered_du=fu, filtered_dv=fv,
                    confidence=confidence, valid=valid, reason=reason,
                    dyaw_deg=delta[0] if valid else None, dpitch_deg=delta[1] if valid else None,
                    latency_ms=1000. * age if math.isfinite(age) else None)
