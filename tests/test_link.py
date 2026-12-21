import json
import math
import os
import subprocess
import unittest

from tools.build_host import compile_c, ROOT
from vision import wire
from vision.wire import Mode
from tests.rig import Rig


class Frames(unittest.TestCase):
    def test_vectors(self):
        vectors = json.loads((ROOT/"protocol/vectors.json").read_text())
        exe = ROOT/"build"/("vectors.exe" if os.name == "nt" else "vectors")
        compile_c(exe, ["tests/vectors.c", "firmware/core/wire.c"])
        actual = subprocess.check_output([str(exe)], text=True, timeout=20).splitlines()
        self.assertEqual(actual, [v["frame"] for v in vectors])
        for v in vectors:
            b = wire.encode(v["kind"], v["seq"], v["time_ms"], bytes.fromhex(v["payload"]))
            self.assertEqual(b.hex(), v["frame"])
            for i in range(len(b)+1):
                parser = wire.Parser()
                packet, = parser.feed(b[:i]) + parser.feed(b[i:])
                self.assertEqual(packet.payload.hex(), v["payload"])

    def test_nonzero_firmware_telemetry(self):
        with Rig() as r:
            n = r.lib.rig_fixture(r.buf)
            self.assertEqual(n, 124)
            frame, = wire.Parser().feed(r.buf.raw[:n])
            self.assertEqual(frame.kind, wire.Kind.TELEMETRY)
            self.assertEqual(wire.decode(frame), dict(
                time_ms=123456, mode=Mode.FAULT, fault=11, token=0x87654321,
                yaw_deg=-127.5, pitch_deg=-492.5, cmd_yaw_deg=-122.125, cmd_pitch_deg=-487.75,
                imu_yaw_deg=30, imu_pitch_deg=-6.5, imu_age_ms=7, feedback_age_ms=19,
                point=416, phase=6, imu_count=11, control_count=12, pair_count=13,
                yaw_count=14, pitch_count=15, timeouts=16, jitter_us=17, missed=18,
                reset_flags=0x80000001, link_errors=20, skew_us=21, sensor_errors=22,
                qw=.75, qx=-.5, qy=.25, qz=-.125, flags=5, raw_yaw_tenths=-1275,
                raw_pitch_tenths=4925))

    def test_single_bit_corruption(self):
        vectors = json.loads((ROOT/"protocol/vectors.json").read_text())
        with Rig() as r:
            for v in vectors:
                data = bytes.fromhex(v["frame"])
                for bit in range(8 * len(data)):
                    damaged = bytearray(data)
                    damaged[bit // 8] ^= 1 << (bit % 8)
                    self.assertFalse(wire.Parser().feed(damaged))
                    if v["kind"] < wire.Kind.ACK:
                        self.assertFalse(r.feed(bytes(damaged)))
            self.assertEqual(r.send(r.tx.stop())["status"], 0)

    def test_corruption_resync(self):
        with Rig() as r:
            stop = r.tx.stop()
            damaged = stop[:-1] + bytes([stop[-1] ^ 2])
            over = stop[:4] + b"\xff\xff" + stop[6:]
            data = b"\x11\xA5" + over + damaged + stop + r.tx.heartbeat()
            self.assertEqual([p.kind for p in wire.Parser().feed(data)], [4, 1])
            replies = []
            for i in range(0, len(data), 3):
                replies.extend(r.feed(data[i:i+3]))
            self.assertEqual([a["kind"] for a in replies], [4, 1])
            self.assertGreaterEqual(r.state()["link_errors"], 2)

    def test_stop_preempts_truncation(self):
        for kind, size in wire.SIZES.items():
            with Rig() as r:
                r.start(Mode.TRACK)
                header = wire.HEADER.pack(wire.MAGIC, 1, kind, size, 0, 0)
                ack, = r.feed(header + r.tx.stop())
                self.assertEqual(ack["status"], 0)
                self.assertEqual(r.state()["mode"], Mode.DISARMED)

    def test_age_sequence_wrap(self):
        with Rig() as r:
            r.tx.seq = 65534
            r.start(Mode.TRACK)
            stale = r.tx.target(2, 1, 1, True, 130)
            self.assertEqual(r.feed(stale)[0]["status"], 2)
            frame = r.tx.target(0x7fffffff, 1, 1)
            r.send(frame)
            self.assertEqual(r.feed(frame)[0]["status"], 2)
            self.assertEqual(r.feed(r.tx.target(0x7fffffff, 5, 5))[0]["status"], 2)
            r.target(0xfffffffe, 2, 2)
            r.target(1, 2, 2)
            delayed = r.tx.target(2, 10, 10)
            r.step(150, heartbeat=False)
            self.assertEqual(r.feed(delayed)[0]["status"], 2)

    def test_one_use_session(self):
        with Rig() as r:
            self.assertEqual(r.feed(r.tx.mode(Mode.SCAN))[0]["status"], 2)
            t = r.send(r.tx.stop())["token"]
            self.assertEqual(r.feed(r.tx.mode(Mode.SCAN, t+1))[0]["status"], 3)
            r.step(510)
            self.assertEqual(r.feed(r.tx.mode(Mode.SCAN, t))[0]["status"], 3)
            r.start(Mode.DRY_RUN)
            self.assertEqual(r.step(200)["pair_count"], 0)
            self.assertEqual(r.feed(r.tx.mode(Mode.HOLD, r.state()["token"]))[0]["status"], 3)


class Safety(unittest.TestCase):
    def test_expiry_between_control_ticks(self):
        for mode, deadline, expected in ((Mode.HOLD, 300, 1), (Mode.TRACK, 600, 6)):
            with self.subTest(mode=mode), Rig() as r:
                r.start(mode)
                state = r.step(deadline + 1, heartbeat=mode == Mode.TRACK)
                self.assertFalse(state["fault"])
                packet = r.tx.heartbeat() if mode == Mode.HOLD else r.tx.target(2, 5, 3)
                self.assertEqual(r.feed(packet)[0]["status"], 2)
                self.assertEqual(r.step(20)["fault"], expected)
                self.assertEqual(r.state()["mode"], Mode.FAULT)

    def test_target_loss_freezes_then_latches(self):
        with Rig() as r:
            r.start(Mode.TRACK)
            r.target(1, 5, -6)
            first = r.step(100)
            self.assertGreater(first["yaw_deg"], 0)
            self.assertLess(first["pitch_deg"], 0)
            r.target(2, 0, 0, False)
            later = r.step(300)
            for key in ("cmd_yaw_deg", "cmd_pitch_deg"):
                self.assertEqual(first[key], later[key])
            self.assertEqual(list(r.extra[2:4]), [0, 0])
            self.assertEqual(r.step(240)["fault"], 6)
            self.assertEqual(r.step(100)["mode"], Mode.FAULT)
            stop = r.send(r.tx.stop())
            self.assertEqual(r.feed(r.tx.mode(Mode.HOLD, stop["token"]))[0]["status"], 3)
            r.send(r.tx.clear())
            still = r.step(100)
            self.assertEqual(still["mode"], Mode.DISARMED)
            self.assertEqual(r.step(150)["pair_count"], still["pair_count"])

    def test_disconnect(self):
        with Rig() as r:
            r.start(Mode.HOLD)
            self.assertEqual(r.step(320, heartbeat=False)["fault"], 1)
            self.assertEqual(r.step(300)["mode"], Mode.FAULT)

    def test_sensor_and_motor_faults(self):
        for flags, expected in ((1, 3), (2, 3), (4, 2), (8, 3), (16, 2), (32, 7)):
            with self.subTest(flags=flags), Rig() as r:
                r.start(Mode.SCAN)
                r.step(100)
                r.inject(flags)
                state = r.step(600)
                self.assertEqual(state["mode"], Mode.FAULT)
                self.assertEqual(state["fault"], expected)
                if expected == 3:
                    self.assertGreater(state["timeouts"], 0)
                r.inject(0)
                self.assertEqual(r.step(200)["mode"], Mode.FAULT)

    def test_two_continuous_joints(self):
        with Rig() as r:
            r.start(Mode.ROTATE)
            samples = [r.step(100) for _ in range(84)]
            self.assertTrue(any(s["flags"] & 2 for s in samples))
            for s in samples:
                self.assertAlmostEqual(sum(s[k]**2 for k in ("qw", "qx", "qy", "qz")), 1, places=5)
            self.assertEqual(samples[-1]["phase"], 4)
            for axis in ("yaw_deg", "pitch_deg"):
                values = [s[axis] for s in samples]
                self.assertEqual(sorted(values), values)
                self.assertAlmostEqual(values[-1], 360, places=1)
            self.assertLess(abs(samples[-1]["imu_pitch_deg"]), .2)
            r.send(r.tx.stop())
            r.step(100)
            r.start(Mode.HOLD)
            s = r.step(100)
            self.assertLess(abs(s["cmd_yaw_deg"]), .05)  # below half a motor quantum
            self.assertEqual(s["raw_yaw_tenths"], 3600)

    def test_delayed_bus_cannot_skip_step_limit(self):
        with Rig() as r:
            r.start(Mode.SCAN)
            r.step(3300)
            r.inject(3)
            r.step(24)
            r.inject(0)
            state = r.step(60)
            self.assertEqual(state["mode"], Mode.FAULT)
            self.assertEqual(state["fault"], 7)

    def test_single_latched_goal(self):
        with Rig() as r:
            r.start(Mode.TRACK)
            r.target(1, 1., 1.)
            sample = r.step(120)
            self.assertTrue(0 < sample["cmd_yaw_deg"] < 1)
            self.assertTrue(0 < sample["cmd_pitch_deg"] < 1)
            stopped = r.step(300)
            self.assertEqual(stopped["cmd_yaw_deg"], sample["cmd_yaw_deg"])
            self.assertTrue(all(math.isfinite(v) for v in stopped.values()))
