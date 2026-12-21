import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from tools import experiments, metrics, profiles


def frame(index, raw=(3, 4), valid=1):
    t = index/25
    return dict(frame_id=index, capture_s=t, processed_s=t+.002, width=640, height=480,
                aim_u=0, aim_v=0, raw_u=raw[0], raw_v=raw[1], valid=valid)


def telemetry(t, phase=0, point=1, yaw=0, pitch=0, mode=4):
    return dict(time_ms=t, phase=phase, point=point, mode=mode, fault=0,
                feedback_age_ms=4, reset_flags=15, jitter_us=7,
                yaw_deg=yaw, pitch_deg=pitch, imu_yaw_deg=yaw,
                cmd_yaw_deg=yaw, cmd_pitch_deg=pitch, imu_count=t//5,
                control_count=t//10, pair_count=t//10, yaw_count=t//10,
                pitch_count=t//10, timeouts=0, link_errors=0, missed=0)


def ideal_scan():
    t = 0
    rows = []
    targets = list(profiles.scan(profiles.RUN_TIMES))
    for phase, (start, end) in enumerate(((0, 0), (0, 296), (296, 384), (384, 680))):
        for i in range(start, end+10):
            p = targets[min(end, i)]
            rows.append(telemetry(t, phase, phase+1, p.yaw_deg, p.pitch_deg))
            t += 10
    rows.append(telemetry(t, 4, 4, -120, -25))
    return rows


class Experiments(unittest.TestCase):
    def test_raw_error_includes_rejected_and_loss(self):
        rows = [frame(0), frame(1, (None, None), 0), frame(1), frame(2, (9, 12), 0), frame(3)]
        report = metrics.vision(rows).summary
        self.assertEqual(report["duplicates"], 1)
        self.assertEqual(report["unique_frames"], 4)
        self.assertAlmostEqual(report["fps"], 25)
        self.assertAlmostEqual(report["rmse_px"], math.sqrt(275/3))
        self.assertEqual(report["valid_fraction"], .5)
        self.assertAlmostEqual(report["reacquisition_s"][0], .08)
        self.assertAlmostEqual(report["mean_latency_ms"], 2)

    def test_target_timing_from_local_ack_log(self):
        rows = [dict(kind=k, parser_errors=0, status=0, rtt_ms=ms)
                for k, ms in ((2, 3), (2, 5), (1, 80))]
        stats = metrics.ack_timing(rows)
        self.assertEqual(stats["target_acks"], 2)
        self.assertEqual(stats["estimated_mean_one_way_ms"], 2)
        self.assertEqual(stats["target_rtt_p95_ms"], 5)

    def test_empty_and_no_valid_cannot_pass(self):
        for rows in ([], [frame(0)], [frame(i, valid=0) for i in range(20)],
                     [frame(i, (None, None), 0) for i in range(20)]):
            self.assertFalse(metrics.vision(rows).summary["meets_target"])
        self.assertIsNone(metrics.vision([]).summary["rmse_px"])

    def test_camera_bad_inputs(self):
        for row in (dict(width=320), dict(raw_v=math.nan), dict(processed_s=.01),
                    dict(raw_u=None, raw_v=None), dict(valid=2)):
            with self.assertRaises(ValueError):
                metrics.vision([frame(1), {**frame(2), **row}])
        self.assertFalse(metrics.vision([frame(1), frame(2, (30, 5))]).summary["meets_target"])

    def test_disturbance_requires_external_matched_trials(self):
        rows = [dict(t_s=i, compensation=c, base_yaw_deg=i*8,
                     external_yaw_deg=178+(2 if c else 10)*i)
                for c in (0, 1) for i in range(2)]
        report = metrics.yaw(rows).summary
        self.assertEqual((report["open_peak_deg"], report["closed_peak_deg"]), (10, 2))
        self.assertAlmostEqual(report["closed_rms_deg"], math.sqrt(2))
        for change in (dict(t_s=1.2), dict(external_yaw_deg=None, imu_yaw_deg=1),
                       dict(base_yaw_deg=9)):
            with self.assertRaises(ValueError):
                metrics.yaw(rows[:3]+[{**rows[-1], **change}])
        with self.assertRaises(ValueError):
            metrics.yaw(rows[:3])

    def test_scan_requires_directed_feedback_and_dwell(self):
        rows = ideal_scan()
        report = metrics.scan(rows).summary
        self.assertTrue(report["complete"])
        self.assertAlmostEqual(report["program_s"], 7.1)
        self.assertEqual(report["yaw_deg_range"], [-120, 120])
        self.assertEqual(report["pitch_deg_range"], [-25, 25])
        self.assertEqual(report["pair_hz"], 100)
        self.assertFalse(metrics.scan(rows[:-1]).summary["complete"])
        self.assertFalse(metrics.scan(rows, (-1, 1)).summary["complete"])
        for key, value in (("pitch_deg", 4), ("yaw_deg", -140), ("fault", 4),
                           ("feedback_age_ms", 80), ("control_count", 0)):
            old, rows[100][key] = rows[100][key], value
            self.assertFalse(metrics.scan(rows).summary["complete"])
            rows[100][key] = old

    def test_frozen_counters_session_change_and_final_drift(self):
        for key in ("imu_count", "control_count", "yaw_count", "pitch_count", "pair_count"):
            with self.subTest(key=key):
                rows = ideal_scan()
                for i, row in enumerate(rows):
                    if 230 <= i <= 250:
                        row[key] = rows[229][key]
                summary = metrics.scan(rows).summary
                self.assertIn(key, summary["stalled_counters"])
                self.assertFalse(summary["complete"])
        for key, val in (("flags", 0), ("skew_us", 3001), ("token", 51)):
            rows = ideal_scan()
            rows[150][key] = val
            self.assertFalse(metrics.scan(rows).summary["complete"])
        rows = ideal_scan()
        rows.append(telemetry(rows[-1]["time_ms"]+40, 4, 4, -118, -25))
        self.assertFalse(metrics.scan(rows).summary["complete"])

    def test_repeated_encoder_values_need_new_feedback(self):
        data = [telemetry(t) for t in range(0, 140, 20)]
        self.assertEqual(metrics.arrival(data, (0, 0)), 100)
        self.assertIsNone(metrics.arrival(data[:-2], (0, 0)))
        self.assertIsNone(metrics.arrival([dict(x, pitch_count=0) for x in data], (0, 0)))
        self.assertIsNone(metrics.arrival(data+[telemetry(140, yaw=1)], (0, 0)))

    def test_failed_endurance_distinguishes_command_and_feedback(self):
        data = [telemetry(t, yaw=-30, pitch=-10, mode=5) for t in range(0, 200, 20)]
        data.extend(telemetry(t, phase=5, point=2, mode=5) for t in range(200, 400, 20))
        data[-1].update(fault=8, phase=6, mode=6)
        report = metrics.endurance_run(data).summary
        self.assertEqual(report["sent"], 2)
        self.assertEqual(report["settled"], 1)
        self.assertEqual(report["timed_out"], 1)
        self.assertEqual(report["skipped"], 414)
        self.assertEqual(report["faults"], [8])
        self.assertFalse(report["complete"])
        self.assertIsNone(report["active_elapsed_s"])
        self.assertIsNone(report["relative_yaw_drift_deg"])
        wrapped = [dict(telemetry(t, mode=5), imu_yaw_deg=a) for t, a in ((0, 179), (20, -179))]
        self.assertEqual(metrics.endurance_run(wrapped).summary["relative_yaw_drift_deg"], 2)

    def test_impossible_limits_and_minimum_times(self):
        budget = profiles.scan_budget()
        self.assertTrue(budget["feasible"])
        self.assertAlmostEqual(budget["configured_including_dwell_s"], 7.1)
        self.assertEqual(budget["segments"][0]["required_rpm"], 22)
        for kwargs in (dict(rpm=(20, 20)), dict(step=(1.2, 1.2)), dict(accel=(250, 300)),
                       dict(travel=(120, 25)), dict(durations=(3.1, .8, 3.1))):
            bad = profiles.scan_budget(**kwargs)
            self.assertFalse(bad["feasible"])
            self.assertTrue(bad["reasons"])
        self.assertGreater(profiles.scan_budget(speed=(50, 50))["min_including_dwell_s"], 7.1)

    def test_import_schedule_bounds(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"run.csv"
            with path.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(profiles.Reference._fields)
                writer.writerows(profiles.endurance())
            self.assertEqual(profiles.load_schedule(path)[0][1:3], (-30, -10))
            path.write_text(path.read_text().replace("-30", "-31"), encoding="utf-8")
            with self.assertRaises(ValueError):
                profiles.load_schedule(path)

    def test_replay_json_and_chart(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            src = out/"frames.json"
            src.write_text(json.dumps([frame(1), frame(2)]), encoding="utf-8")
            report = experiments.run("vision", out, src)
            self.assertEqual(report["origin"], "replay")
            self.assertEqual(json.loads((out/"vision.json").read_text())["rmse_px"], 5)
            ElementTree.parse(out/"vision.svg")
            src.write_text(json.dumps([dict(frame(1), origin="simulation")]), encoding="utf-8")
            with self.assertRaises(ValueError):
                experiments.run("vision", out, src, "hardware")
            for label in ("synthetic", "host simulation", "video", "replay"):
                src.write_text(json.dumps([dict(frame(1), origin=label)]), encoding="utf-8")
                with self.assertRaises(ValueError):
                    experiments.run("vision", out, src, "hardware")
            src.write_text(json.dumps([frame(1), frame(2)]), encoding="utf-8")
            (out/"session.json").write_text('{"source":"synthetic"}', encoding="utf-8")
            with self.assertRaises(ValueError):
                experiments.run("vision", out, src, "hardware")

    def test_detached_csv_retains_offline_identity(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            src = out / "vision.csv"
            rows = [dict(frame(1), source="synthetic"), dict(frame(2), source="synthetic")]
            with src.open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            self.assertEqual(experiments.run("vision", out, src)["input_source"], "synthetic")
            for tag in ("hardware", "historical"):
                with self.assertRaises(ValueError):
                    experiments.run("vision", out, src, tag)

    def test_firmware_tracking_with_occlusion(self):
        rows = list(experiments.simulate("vision"))
        report, curves, _ = metrics.vision(rows)
        self.assertTrue(report["meets_target"])
        self.assertEqual(report["valid_frames"], 193)
        self.assertAlmostEqual(report["reacquisition_s"][0], .28)
        errors = [value for t, value in curves["Raw center error"]]
        for start, end in ((0, 93), (100, 200)):
            self.assertGreater(errors[start], 20)
            self.assertLessEqual(max(errors[end-10:end]), 3)

    def test_firmware_scan_timing_and_endpoints(self):
        rows = list(experiments.simulate("scan"))
        report = metrics.scan(rows).summary
        self.assertTrue(report["complete"])
        self.assertAlmostEqual(report["program_s"], 7.1)
        for actual, nominal in zip(report["segment_program_s"], profiles.RUN_TIMES):
            self.assertAlmostEqual(actual, nominal+.1)
        self.assertLessEqual(report["feedback_s"], report["program_s"])
        self.assertLessEqual(report["confirmation_s_from_scan"][0], 0)
        self.assertEqual(report["yaw_deg_range"], [-120, 120])
        self.assertEqual(report["pitch_deg_range"], [-25, 25])
        # Neither missing start nor a reboot can certify the cycle.
        self.assertFalse(metrics.scan([s for s in rows if s["phase"]]).summary["complete"])
        self.assertFalse(metrics.scan(rows+[telemetry(5, mode=0)]).summary["complete"])

    def test_firmware_yaw(self):
        report = metrics.yaw(experiments.simulate("yaw")).summary
        self.assertTrue(report["closed_within_3_deg"])
        self.assertGreater(report["open_peak_deg"], 10)
        self.assertLess(report["closed_rms_deg"], report["open_rms_deg"])

    def test_board_rate_scan_feedback(self):
        from tests.rig import Mode, Rig
        # Poll the MCU at the nominal board rate, at four offsets relative
        # to the 10 ms controller. Phase 4 may first be seen after the handoff.
        for offset in (0, 11, 22, 33):
            with self.subTest(offset=offset), Rig() as rig:
                rig.start(Mode.SCAN)
                rows = [rig.step(offset)]
                while rows[-1]["phase"] != 4 and len(rows) < 300:
                    rows.append(rig.step(40))
                self.assertTrue(metrics.scan(rows).summary["complete"])

    def test_firmware_endurance_counted_by_feedback(self):
        rows = list(experiments.simulate("endurance"))
        report = metrics.endurance_run(rows).summary
        self.assertTrue(report["complete"])
        self.assertEqual((report["sent"], report["settled"]), (416, 416))
        self.assertGreaterEqual(report["active_elapsed_s"], 1200)
        self.assertLessEqual(report["first_confirmation_s"], 0)
        self.assertLessEqual(report["last_confirmation_s"], report["active_elapsed_s"])
        old = rows[300]["phase"]
        rows[300]["phase"] = 4
        self.assertFalse(metrics.endurance_run(rows).summary["complete"])
        rows[300]["phase"] = old
        # Keep the command, timestamps, IDs and completion bits intact.
        # Corrupt only measured position through the final dwell.
        for s in rows:
            if s["point"] == 416:
                s["yaw_deg"] = 0
        report = metrics.endurance_run(rows).summary
        self.assertFalse(report["complete"])
        self.assertEqual(report["missing_waypoints"], [416])


if __name__ == "__main__":
    unittest.main()
