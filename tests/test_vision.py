"""No hardware, including the serial session and calibration exercises."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from vision import wire
from vision.__main__ import parse, run
from vision.calibrate import calibrate, register
from vision.capture import Latest, synthetic_frame
from vision.link import Link
from vision.pipeline import Camera, Pipeline


class PipelineTests(unittest.TestCase):
    def test_projection_meets_mcu_limits_before_startup(self):
        model = Pipeline.synthetic(fx=10.)
        row = model.process(synthetic_frame(20), 1, 0., .001)
        self.assertEqual(row["reason"], "outside_mcu_range")
        self.assertFalse(row["valid"])
        self.assertIsNone(row["dyaw_deg"])
        with self.assertRaises(ValueError):
            Camera(640.5, 480, model.camera.K, model.camera.dist)
        K = model.camera.K.copy()
        K[0, 1] = 1.
        with self.assertRaises(ValueError):
            Camera(640, 480, K, model.camera.dist)

    def test_los_and_aim(self):
        p = Pipeline.synthetic(aim=(300., 260.))
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.circle(img, (355, 225), 12, (0, 0, 255), -1)
        row = p.process(img, 0, 0, .004)
        self.assertEqual((row["du"], row["dv"]), (55, -35))
        self.assertEqual(row["latency_ms"], 4)
        self.assertGreater(row["dyaw_deg"], 0)
        self.assertGreater(row["dpitch_deg"], 0)

    def test_confidence_and_duplicates(self):
        p = Pipeline.synthetic()
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.rectangle(img, (100, 100), (112, 200), (0, 0, 255), -1)
        self.assertEqual(p.process(img, 1, 1., 1.)["reason"], "low_confidence")
        row = p.process(synthetic_frame(0), 2, 1.04, 1.04)
        self.assertEqual(row["valid"], 1)  # weak observation did not hijack association
        self.assertEqual(p.process(img, 2, 1.08, 1.08)["reason"], "out_of_order")
        self.assertEqual(p.process(img, 3, 1.04, 1.08)["reason"], "out_of_order")

    def test_invalid_no_corrections(self):
        p = Pipeline.synthetic()
        for i, (frame, lag, expected) in enumerate([
                (synthetic_frame(0), .2, "expired"), (None, .01, "no_frame"),
                (synthetic_frame(65), .01, "missing"), (synthetic_frame(1), -.1, "bad_time")]):
            row = p.process(frame, i, i, i + lag)
            self.assertEqual(row["reason"], expected)
            self.assertEqual(row["valid"], 0)
            self.assertIsNone(row["dyaw_deg"])
            self.assertIsNone(row["dpitch_deg"])

    def test_unregistered_camera_and_bad_resolution(self):
        p = Pipeline(640, 480)
        row = p.process(synthetic_frame(1), 1, 1., 1.)
        self.assertEqual(row["reason"], "pixel_only")
        self.assertIsNotNone(row["raw_u"])
        self.assertEqual(row["valid"], 0)
        with self.assertRaises(ValueError):
            p.process(synthetic_frame(2, width=400), 2, 2., 2.)
        with self.assertRaises(ValueError):
            Camera.load(Path(__file__).resolve().parents[1] / "config/camera.example.json")

    def test_invalid_calibration_does_not_open_devices(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "intrinsics.json"
            for obj in (None, [], {"source": "calibrated"},
                        {"source": "calibrated", "width": 640, "height": 480,
                         "K": {"invalid": 1}, "distortion": [0] * 4}):
                path.write_text(json.dumps(obj), encoding="utf-8")
                args = parse(["--source", "camera", "--mode", "track", "--arm",
                              "--port", "fake", "--calibration", str(path)])
                with patch("vision.__main__.open_port") as port, patch("vision.capture.camera") as cap:
                    with self.assertRaises(ValueError):
                        run(args)
                    cap.assert_not_called()
                    port.assert_not_called()

    def test_intrinsics_and_distortion(self):
        K = np.array([[500., 0, 320], [0, 510, 240], [0, 0, 1]])
        D = np.array([.1, 0, 0, 0, 0])
        model = Camera(640, 480, K, D, np.eye(2))
        point, _ = cv2.projectPoints(np.array([[.25, -.15, 1.]]), np.zeros(3), np.zeros(3), K, D)
        dy, dp = model.correction((320, 240), point.reshape(-1))
        self.assertAlmostEqual(dy, math.degrees(math.atan(.25)), places=6)
        self.assertAlmostEqual(dp, math.degrees(math.atan2(.15, math.hypot(1, .25))), places=6)

    def test_registration_recovers_axis_swap_and_sign(self):
        K = np.array([[500., 0, 320], [0, 500, 240], [0, 0, 1]])
        model = Camera(640, 480, K, np.zeros(5))
        d = 500 * math.tan(math.radians(2))
        matrix = register(model, (320, 240), (320, 240+d), (320+d, 240), (2, 2))
        np.testing.assert_allclose(matrix, [[0, 1], [-1, 0]], atol=1e-6)
        with self.assertRaises(ValueError):
            register(model, (320, 240), (310, 240), (300, 240), (2, 2))

    def test_checkerboards(self):
        # Eight distinct pinhole views of a planar target. No camera required.
        K = np.array([[500., 0, 320], [0, 510., 240], [0, 0, 1]])
        board = np.kron((np.indices((7, 10)).sum(axis=0) % 2).astype(np.uint8),
                        np.full((40, 40), 255, np.uint8))
        object_corners = np.array([[-5., -3.5, 0], [5, -3.5, 0], [5, 3.5, 0], [-5, 3.5, 0]])
        pixels = np.float32([[0, 0], [399, 0], [399, 279], [0, 279]])
        with tempfile.TemporaryDirectory() as folder:
            paths = []
            for i in range(8):
                rvec = np.array([.25 * math.sin(i), .32 * math.cos(i), .1 * (i - 3)])
                tvec = np.array([.3 * (i - 3), .3 * math.cos(i), 15 + .5 * i])
                out, _ = cv2.projectPoints(object_corners, rvec, tvec, K, None)
                H = cv2.getPerspectiveTransform(pixels, out.reshape(-1, 2).astype(np.float32))
                image = cv2.warpPerspective(board, H, (640, 480), borderValue=170)
                path = Path(folder) / f"{i}.png"
                path.write_bytes(cv2.imencode(".png", image)[1].tobytes())
                paths.append(path)
            data = calibrate(paths, 9, 6, 25)
            self.assertEqual(data["views"], 8)
            self.assertLess(data["rms_px"], 1)
            self.assertLess(abs(data["K"][0][0] - 500), 30)
            self.assertIsNone(data["axis_map"])
            paths[-1].write_bytes(paths[0].read_bytes())
            with self.assertRaisesRegex(ValueError, "different views"):
                calibrate(paths, 9, 6, 25)


class FakeUART:
    """Loopback responder that implements only the Pi wire interface."""
    def __init__(self):
        self.received = []
        self.rx = bytearray()
        self.parser = wire.Parser()
        self.mode_status = 0
        self.ack = True

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, frame):
        packet, = self.parser.feed(frame)
        self.received.append(packet)
        status = self.mode_status if packet.kind == wire.Kind.MODE else 0
        payload = wire.ACK.pack(packet.seq, packet.kind, status, 456)
        if self.ack:
            self.rx += wire.encode(wire.Kind.ACK, len(self.received), 123, payload)
        return len(frame)

    def read(self, size):
        data = self.rx[:size]
        del self.rx[:size]
        return data

    def telemetry(self, mode, phase=0, fault=0):
        fields = dict.fromkeys(wire.FIELDS, 0)
        fields.update(mode=mode, phase=phase, fault=fault, token=456)
        payload = wire.TELEMETRY.pack(*fields.values())
        self.rx += wire.encode(wire.Kind.TELEMETRY, 234, 432, payload)


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.uart = FakeUART()
        self.now = 10.
        self.events = []
        self.link = Link(self.uart, lambda k, v: self.events.append((k, v)), lambda: self.now)

    def test_token_handshake_single_update_and_age(self):
        self.link.begin("track")
        stop, mode = self.uart.received
        self.assertEqual(stop.kind, wire.Kind.STOP)
        self.assertEqual(wire.decode(mode), dict(mode=wire.Mode.TRACK, token=456))
        self.link.poll()
        row = Pipeline.synthetic().process(synthetic_frame(2), 1, 10, 10)
        self.link.target(row)
        self.link.target(row)
        self.now += .13
        self.link.target(dict(row, frame_id=2))
        self.link.poll()
        targets = [wire.decode(p) for p in self.uart.received if p.kind == wire.Kind.TARGET]
        self.assertEqual(len(targets), 2)
        self.assertEqual(targets[0]["valid"], 1)
        self.assertEqual(targets[1]["valid"], 0)
        self.assertEqual(targets[1]["dpitch_deg"], 0)
        self.link.stop()
        self.assertIsNone(self.link.mode)

    def test_refused_mode_and_clear(self):
        self.uart.mode_status = 3
        with self.assertRaises(RuntimeError):
            self.link.begin("hold")
        self.assertIsNone(self.link.mode)
        self.link.begin("clear")
        self.assertIsNone(self.link.mode)
        self.assertEqual(self.uart.received[-1].kind, wire.Kind.CLEAR)

    def test_partial_and_stale_telemetry(self):
        self.link.begin("scan")
        self.uart.telemetry(wire.Mode.SCAN, phase=4)
        tail = self.uart.rx[-12:]
        del self.uart.rx[-12:]
        self.uart.ack = False
        self.link.poll()
        self.assertFalse(self.link.finished)
        self.uart.rx += tail
        self.link.poll()
        self.assertTrue(self.link.finished)
        self.assertEqual(self.events[-1][1]["time_ms"], 432)
        self.now += .25
        with self.assertRaises(TimeoutError):
            self.link.poll()

    def test_fault_and_reboot(self):
        for mode in (wire.Mode.FAULT, wire.Mode.DISARMED):
            self.link.begin("hold")
            self.uart.telemetry(mode, fault=int(mode == wire.Mode.FAULT))
            with self.assertRaises(RuntimeError):
                self.link.poll()
            self.link.stop()

    def test_buffered_late_data_cannot_finish(self):
        for delay in (.21, .25):
            self.link.begin("scan")
            if delay < .24:
                self.link.poll()  # Leave the ACK in the receive buffer.
            self.uart.telemetry(wire.Mode.SCAN, phase=4)
            self.now += delay
            with self.assertRaises(TimeoutError):
                self.link.poll()
            self.assertFalse(self.link.finished)
            self.link.stop()

    def test_wrong_ack_session(self):
        self.link.begin("hold")
        self.link.poll()
        self.uart.rx.clear()
        payload = wire.ACK.pack(self.link.tx.seq, wire.Kind.HEARTBEAT, 0, 457)
        self.uart.rx += wire.encode(wire.Kind.ACK, 987, 432, payload)
        with self.assertRaisesRegex(RuntimeError, "session changed"):
            self.link.poll()

    def test_missing_ack(self):
        self.link.begin("dry_run")
        self.uart.ack = False
        self.link.poll()
        self.now += .21
        self.uart.telemetry(wire.Mode.DRY_RUN)
        with self.assertRaises(TimeoutError):
            self.link.poll()

    def test_replayed_telemetry_cannot_complete(self):
        self.link.begin("scan")
        self.uart.telemetry(wire.Mode.SCAN, phase=1)
        self.link.poll()
        self.now += .12
        self.uart.telemetry(wire.Mode.SCAN, phase=4)  # same sequence and timestamp
        self.link.poll()
        self.assertFalse(self.link.finished)
        self.now += .13
        self.uart.telemetry(wire.Mode.SCAN, phase=4)
        with self.assertRaises(TimeoutError):
            self.link.poll()

    def test_pi_session_with_c_mcu(self):
        from tests.rig import Rig
        import ctypes

        class NativeUART(FakeUART):
            def write(self, frame):
                buf = ctypes.create_string_buffer(512)
                n = rig.lib.rig_rx(rig.ptr, frame, len(frame), buf)
                self.rx += buf.raw[:n]
                return len(frame)

            def advance(self):
                rig.step(40, heartbeat=False)
                size = rig.lib.rig_read(rig.ptr, rig.buf, rig.extra)
                self.rx += rig.buf.raw[:size]

        with Rig() as rig:
            port = NativeUART()
            link = Link(port, lambda k, v: self.events.append((k, v)),
                        lambda: rig.now * .001)
            link.begin("track")
            p = Pipeline.synthetic()
            for i in range(14):
                frame = np.zeros((480, 640, 3), np.uint8)
                if i < 8:
                    cv2.circle(frame, (335, 225), 14, (0, 0, 255), -1)
                t = rig.now * .001
                link.poll()
                link.target(p.process(frame, i, t, t))
                port.advance()
            link.poll()
            state = rig.state()
            self.assertGreater(state["yaw_deg"], 0)
            self.assertGreater(state["pitch_deg"], 0)
            self.assertEqual(state["fault"], 0)
            self.assertEqual(list(rig.extra[2:4]), [0., 0.])
            self.assertEqual(sum(k == "telemetry" for k, _ in self.events), 14)
            link.stop()
            self.assertEqual(rig.state()["mode"], wire.Mode.DISARMED)


class CliTests(unittest.TestCase):
    def test_truncated_motion_run_stops_and_reports_incomplete(self):
        uart = FakeUART()
        uart.close = lambda: None
        with tempfile.TemporaryDirectory() as parent, patch("vision.__main__.open_port", return_value=uart):
            opts = parse(["--mode", "scan", "--port", "fake", "--arm", "--seconds", ".005",
                          "--out", str(Path(parent)/"early")])
            with self.assertRaisesRegex(RuntimeError, "before MCU completion"):
                run(opts)
        self.assertEqual(uart.received[-1].kind, wire.Kind.STOP)

    def test_never_arm_implicitly(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for args in ("--mode hold --port dummy", "--mode track --port dummy --arm",
                         "--source synthetic --port dummy", "--arm",
                         "--source video --video sample.avi --port dummy",
                         "--mode scan --arm", "--mode clear"):
                with self.assertRaises(SystemExit):
                    parse(args.split())
        self.assertFalse(parse([]).arm)

    def test_camera_single_slot(self):
        class CameraMock:
            def __init__(self):
                self.count = 0
                self.pending = threading.Event()
                self.ready = threading.Event()

            def read(self):
                if self.count == 7:
                    self.ready.set()
                    self.pending.wait(.25)
                self.count += 1
                return True, self.count

            def release(self):
                self.closed = True

        mock = CameraMock()
        cap = Latest(mock)
        try:
            self.assertTrue(mock.ready.wait(.2))
            idx, ts, data = cap.take()
            self.assertEqual((idx, data), (6, 7))
            self.assertLessEqual(ts, time.monotonic())
            self.assertIsNone(cap.take(.001))
        finally:
            mock.pending.set()
            cap.close()
        self.assertTrue(mock.closed)

    def test_session_files_and_replay(self):
        with tempfile.TemporaryDirectory() as parent, contextlib.redirect_stdout(io.StringIO()):
            original = Path(parent) / "source"
            replay = Path(parent) / "replay"
            run(parse(["--fast", "--frames", "15", "--save-video", "--out", str(original)]))
            run(parse(["--source", "video", "--video", str(original / "capture.avi"),
                       "--fast", "--out", str(replay)]))
            for folder, label in ((original, "synthetic"), (replay, "video")):
                self.assertEqual(json.loads((folder / "session.json").read_text())["source"], label)
                with (folder / "vision.csv").open(newline="") as f:
                    rows = list(csv.DictReader(f))
                self.assertEqual(len(rows), 15)
                self.assertTrue(all(row["source"] == label for row in rows))
                self.assertEqual(rows[0]["valid"], "1" if label == "synthetic" else "0")
                self.assertTrue(float(rows[-1]["media_s"]) > float(rows[0]["media_s"]))
                self.assertFalse((folder / "telemetry.csv").exists())
