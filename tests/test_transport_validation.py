"""Malformed input must never authorize tracking or refresh a session."""
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from vision import wire
from vision.link import Link
from vision.pipeline import Camera, Pipeline
from vision.record import Recorder


class Port:
    def __init__(self):
        self.writes = []
        self.rx = bytearray()

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def read(self, n):
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data


class TestTransportValidation(unittest.TestCase):
    def setUp(self):
        self.port = Port()
        self.link = Link(self.port, lambda *_: None, lambda: 10.)
        self.link.mode = wire.Mode.TRACK
        self.link.telemetry_s = 9.95
        self.link.token = 42
        self.good = dict(frame_id=1, capture_s=9.99, valid=1, dyaw_deg=1., dpitch_deg=-1.)

    def test_boolean_text_cannot_authorize_tracking(self):
        for flag in ("false", "0", "1", -1, 2, None, 0.5, np.nan):
            with self.subTest(flag=flag), self.assertRaises(ValueError):
                wire.Sender().target(1, 1, 1, flag)

    def test_rejected_row_does_not_consume_sequence(self):
        for key, bad in (("valid", "false"), ("capture_s", True), ("frame_id", True),
                         ("frame_id", 1.5), ("dyaw_deg", True), ("dpitch_deg", np.inf)):
            with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                self.link.target(dict(self.good, **{key: bad}))
        self.assertEqual(self.link.last_frame, -1)
        self.assertFalse(self.port.writes)
        self.link.target(self.good)
        self.assertEqual(len(self.port.writes), 1)

    def test_valid_flag_and_wrap_remain_compatible(self):
        sender = wire.Sender(lambda: 0x100000002)
        for valid in (0, False, 1, True):
            raw = sender.target(0x100000005, 1., 2., valid, 70000)
            frame, = wire.Parser().feed(raw)
            self.assertEqual(frame.time_ms, 2)
            self.assertEqual(wire.decode(frame), dict(frame_id=5, dyaw_deg=float(valid),
                             dpitch_deg=2.*valid, valid=int(valid), age_ms=65535))

    def test_invalid_number_contract(self):
        for vals in ((1, True, 2., True, 0), (1, 1., False, True, 0), (1, 1., 2., True, True),
                     (False, 1., 2., True, 3), (-1, 1., 2., True, 1),
                     (1, 10**400, 0, True, 0), (1, 1e45, 0, True, 0), (1, 1., 2., True, "1")):
            with self.subTest(vals=vals), self.assertRaises(ValueError):
                wire.Sender().target(*vals)

    def test_corrupt_telemetry_neither_completes_nor_refreshes(self):
        self.link.mode = wire.Mode.SCAN
        data = dict.fromkeys(wire.FIELDS, 0)
        data.update(mode=wire.Mode.SCAN, token=42, phase=4, qw=float("nan"))
        self.port.rx.extend(wire.encode(wire.Kind.TELEMETRY, 5, 330, wire.TELEMETRY.pack(*data.values())))
        with self.assertRaises(RuntimeError):
            self.link.poll()
        self.assertEqual(self.link.telemetry_s, 9.95)
        self.assertFalse(self.link.finished)
        self.assertIsNone(self.link.last_telemetry)

    def test_calibration_requires_numbers(self):
        values = [320, 240, [[500, 0, 160], [0, 500, 120], [0, 0, 1]], [0]*5, [[1, 0], [0, 1]]]
        for i, item in ((2, [[True, 0, 160], [0, 500, 120], [0, 0, 1]]),
                        (3, ["0", 0, 0, 0, 0]), (4, [[True, 0], [0, 1]])):
            with self.subTest(index=i), self.assertRaises(ValueError):
                Camera(*(values[:i] + [item] + values[i+1:]))

    def test_injected_measurement_cannot_exceed_confidence_scale(self):
        obs = SimpleNamespace(raw_px=(55., 30.), filtered_px=(55., 30.), confidence=2.)
        detector = SimpleNamespace(update=lambda pixels, stamp: obs)
        p = Pipeline.synthetic(80, 60, detector=detector)
        frame = np.zeros((60, 80, 3), np.uint8)
        result = p.process(frame, 0, 0., 0.)
        self.assertFalse(result["valid"])
        self.assertIsNone(result["dyaw_deg"])

    def test_invalid_frame_does_not_break_ordering(self):
        p = Pipeline.synthetic(80, 60)
        for frame in (True, 1.5, np.inf, np.nan):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                p.process(None, frame, 1., 1.)
        self.assertEqual(p.last_id, -1)

    def test_closed_recorder_rejects_new_samples(self):
        cfg = SimpleNamespace(source="synthetic", mode="track", width=80, height=60, color="red",
                              fps=30, fast=True, aim=None, min_area=12, confidence=.8, gate=7,
                              hold=.02, tau=.02, port=None, calibration=None)
        with tempfile.TemporaryDirectory() as d:
            r = Recorder(Path(d) / "record", cfg)
            r("vision", {"frame_id": 1})
            r.close()
            r.close()
            with self.assertRaises(OSError):
                r("vision", {"frame_id": 2})

    def test_crc_damage_and_valid_frame_in_same_chunk(self):
        raw = wire.Sender().target(7, 1., 1.)
        bad = raw[:-2] + struct.pack("<H", int.from_bytes(raw[-2:], "little") ^ 1)
        for i in range(len(raw)+1):
            p = wire.Parser()
            frames = p.feed(bad+raw[:i]) + p.feed(raw[i:])
            self.assertEqual([wire.decode(f)["frame_id"] for f in frames], [7])
            self.assertEqual(p.errors, 1)
