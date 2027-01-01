"""Host fixtures exercise the actual estimator, target parser and scheduler."""
import math
import unittest

import cv2
import numpy as np

from tests.rig import Mode, Rig
from tools.disturbance import bias_step, delayed_target
from tools.imu_replay import estimate
from vision.pipeline import Pipeline
from vision.tracker import BlobTracker


def image(*markers):
    frame = np.zeros((240, 320, 3), np.uint8)
    for x, radius in markers:
        cv2.circle(frame, (x, 120), radius, (0, 0, 255), -1)
    return frame


class Association(unittest.TestCase):
    def test_low_quality_is_measured_but_invalid(self):
        frame = image()
        cv2.rectangle(frame, (12, 30), (150, 43), (0, 0, 255), -1)
        tracker = BlobTracker(min_confidence=.6)
        rejected = tracker.update(frame, 1.)
        self.assertIsNotNone(rejected.raw_px)
        self.assertIsNone(rejected.filtered_px)
        self.assertFalse(rejected.valid)
        self.assertTrue(tracker.update(image((250, 12)), 1.04).valid)

    def test_loss_with_distractor_keeps_identity(self):
        tracker = BlobTracker()
        tracker.update(image((60, 12)), 1.)
        self.assertFalse(tracker.update(image(), 1.04).valid)
        # The large distractor is closer to the last observation.
        m = tracker.update(image((54, 24), (100, 12)), 1.08)
        self.assertEqual(m.raw_px, (100, 120))

    def test_ambiguous_reappearance_holds_until_clear(self):
        pipe = Pipeline.synthetic(width=320, height=240)
        pipe.process(image((160, 12)), 0, 0., .001)
        for i, t in enumerate((.04, .2, .32), 1):
            m = pipe.process(image((126, 12), (194, 12)), i, t, t + .002)
            self.assertFalse(m["valid"])
            self.assertIsNone(m["dyaw_deg"])
        m = pipe.process(image((194, 12)), 4, .36, .363)
        self.assertTrue(m["valid"])
        self.assertEqual(m["filtered_u"], 194)

    def test_no_lock_on_two_indistinguishable_markers(self):
        tracker = BlobTracker()
        self.assertFalse(tracker.update(image((44, 15), (228, 15)), 0.).valid)
        self.assertEqual(tracker.update(image((44, 15)), .04).raw_px, (44, 120))


class SensorControl(unittest.TestCase):
    def test_motion_cannot_be_averaged_into_startup_bias(self):
        for sign in (1, -1):
            def readings(sign=sign):
                for i in range(800):
                    omega = sign * (.9 if i < 200 else -.9 if i < 400 else .2)
                    ts = 5000 * (i + 1)
                    yield ts, ts, 0., 0., -1., 0., 0., omega
            data = list(estimate(readings()))
            self.assertEqual(data[399][1], "calibrating")
            self.assertEqual(data[-1][1], "ready")
            self.assertAlmostEqual(data[-1][6], .2 * sign, places=6)

    def test_gravity_observes_tilt_but_not_absolute_heading(self):
        for rate in (-.1, .1):
            m = bias_step(rate, 60)
            self.assertLess(m["tail_pitch_rms_deg"], .005)
            self.assertAlmostEqual(m["yaw_end_deg"], rate * 60, delta=.02)

    def test_slow_real_turn_is_preserved(self):
        def turn():
            for i in range(4400):
                angle = max(0, i - 399) * .2 / 200
                t = (i + 1) * 5000
                a = math.radians(angle)
                yield t, t, math.sin(a), 0., -math.cos(a), 0., .2 if angle else 0., 0.
        data = list(estimate(turn()))
        self.assertAlmostEqual(data[-1][3], 4., delta=.005)

    def test_compensates_for_motion_since_capture(self):
        for phase in (0., .8, -1.35):
            reference = delayed_target(0, phase)
            for age in (20, 40, 60, 80):
                with self.subTest(phase=phase, age=age):
                    run = delayed_target(age, phase)
                    self.assertEqual(run["n"], 800)
                    self.assertLessEqual(run["radial_rms_deg"], reference["radial_rms_deg"] + .12)
                    self.assertLessEqual(run["max_deg"], reference["max_deg"] + .25)

    def test_reject_capture_before_track_or_before_newer_measurement(self):
        with Rig() as rig:
            rig.start(Mode.TRACK)
            self.assertEqual(rig.feed(rig.tx.target(1, 9, 0, True, 80))[0]["status"], 2)
            rig.step(110)
            rig.target(2, 2., 0.)
            rig.step(10)
            self.assertEqual(rig.feed(rig.tx.target(3, -8, 0, True, 70))[0]["status"], 2)
            rig.step(50)
            rig.target(4, -2., 0., age_ms=10)
            self.assertFalse(rig.step(40)["fault"])

    def test_encoder_reply_after_stop_cannot_rearm(self):
        with Rig() as rig:
            rig.start(Mode.HOLD)
            rig.step(80)
            rig.inject(3)  # drop both replies, including any pending request
            token = rig.send(rig.tx.stop())["token"]
            rig.step(12)
            refused = rig.feed(rig.tx.mode(Mode.HOLD, token))[0]
            self.assertEqual(refused["status"], 3)
            self.assertEqual(rig.state()["mode"], Mode.DISARMED)
            rig.inject(0)
            rig.step(50)
            self.assertEqual(rig.state()["mode"], Mode.DISARMED)
            rig.start(Mode.HOLD)
            self.assertEqual(rig.step(50)["mode"], Mode.HOLD)

    def test_stacked_link_and_sensor_faults_require_explicit_reset(self):
        with Rig() as rig:
            rig.start(Mode.SCAN)
            rig.step(120)
            rig.inject(16 | 8 | 3)
            fault = rig.step(390, heartbeat=False)
            self.assertEqual(fault["fault"], 2)
            rig.inject(0)
            # STOP resynchronizes the serial session. It does not clear a fault.
            rig.send(rig.tx.stop())
            self.assertEqual(rig.step(120)["fault"], 2)
            rig.send(rig.tx.clear())
            self.assertEqual(rig.state()["mode"], Mode.DISARMED)
            token = rig.send(rig.tx.stop())["token"]
            self.assertEqual(rig.feed(rig.tx.mode(Mode.HOLD, token))[0]["status"], 3)
            rig.step(2050, heartbeat=False)
            rig.start(Mode.HOLD)
            self.assertFalse(rig.step(100)["fault"])

    def test_bad_test_vectors_are_refused(self):
        for bad in (-1, 7, 125, float("nan")):
            with self.assertRaises(ValueError):
                delayed_target(bad)
        with self.assertRaises(ValueError):
            bias_step(float("nan"))
