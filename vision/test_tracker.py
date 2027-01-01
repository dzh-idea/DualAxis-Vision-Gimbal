"""Deterministic synthetic tests. No camera, files or motors."""
import unittest

import cv2
import numpy as np

from typing import TYPE_CHECKING

if TYPE_CHECKING or __package__:
    from .tracker import BlobTracker
else:
    from tracker import BlobTracker


def scene(*markers):
    hsv = np.zeros((100, 160, 3), dtype=np.uint8)
    for x, hue, radius in markers:
        cv2.circle(hsv, (x, 50), radius, (hue, 255, 255), -1)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


class TrackerTests(unittest.TestCase):
    def test_hue_wrap_and_minimum_area(self):
        for hue in (0, 179):
            m = BlobTracker().update(scene((24, hue, 10), (120, 60, 18)), 1.0)
            self.assertEqual(m.raw_px, (24.0, 50.0))
            self.assertGreaterEqual(m.area_px, 250)
        self.assertFalse(BlobTracker().update(scene((24, 0, 3)), 1.0).valid)
        green = BlobTracker("green", min_area_px=20)
        self.assertEqual(green.update(scene((24, 0, 10), (100, 60, 3)), 1).raw_px, (100, 50))

    def test_continuity_and_filter(self):
        tracker = BlobTracker()
        tracker.update(scene((20, 0, 10)), 0)
        m = tracker.update(scene((30, 0, 10), (115, 0, 22)), 0.05)
        self.assertEqual(m.raw_px, (30, 50))
        self.assertTrue(20 < m.filtered_px[0] < 30)

    def test_loss_and_reacquisition(self):
        tracker = BlobTracker(gate_px=25, hold_s=0.25)
        tracker.update(scene((20, 0, 10)), 1)
        for i, image in enumerate((None, np.empty((0, 0, 3)), scene(), scene((100, 0, 15))), 1):
            m = tracker.update(image, 1 + i * 0.04)
            self.assertFalse(m.valid)
            self.assertIsNone(m.filtered_px)
        self.assertTrue(tracker.update(scene((21, 0, 10)), 1.2).valid)
        self.assertEqual(tracker.update(scene((100, 0, 15)), 1.5).filtered_px, (100, 50))

    def test_stale_frames_cannot_update_state(self):
        tracker = BlobTracker()
        image = scene((20, 0, 10))
        tracker.update(image, 5)
        for t in (5, 4, float("nan")):
            self.assertFalse(tracker.update(image, t).valid)
        self.assertTrue(tracker.update(image, 5.05).valid)


if __name__ == "__main__":
    unittest.main()
