"""Host integration checks for the raw-sample to C-estimator path."""
import csv
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.imu_replay import COLUMNS, estimate, fixture, read_samples, replay


class SensorReplay(unittest.TestCase):
    def test_quaternion_and_axis_signs(self):
        rows = list(estimate(fixture()))
        self.assertEqual(len(rows), 1000)
        self.assertEqual(rows[398][1:], ("calibrating",) + ("",) * 9)
        self.assertEqual(rows[399][:2], (2_000_000, "ready"))
        for actual, expected in zip(rows[399][4:7], (0.1, -0.2, 0.3)):
            self.assertAlmostEqual(actual, expected, places=6)
        self.assertAlmostEqual(rows[599][2], 30, delta=0.01)
        self.assertAlmostEqual(rows[-1][2], 30, delta=0.01)
        self.assertAlmostEqual(rows[-1][3], 15, delta=0.03)
        for row in rows[399:]:
            self.assertAlmostEqual(math.hypot(*row[-4:]), 1, places=10)

    def test_mcu_timer_wrap(self):
        shifted = [(g + 2**32 - 2300000, a + 2**32 - 2300000, *v)
                   for g, a, *v in fixture()]
        normal = list(estimate(fixture()))
        wrapped = list(estimate(shifted))
        self.assertEqual([x[1:] for x in normal], [x[1:] for x in wrapped])

    def test_sensor_rejection_needs_new_bias_window(self):
        resting: list[tuple[int, ...]] = [(5000 * i, 5000 * i, 0, 0, -1, 0, 0, 0) for i in range(1, 802)]
        for failure in ("saturation", "skew", "gap"):
            with self.subTest(failure):
                samples = resting.copy()
                g, a, *v = samples[400]
                if failure == "saturation":
                    samples[400] = (g, a, *v[:-1], 249)
                elif failure == "skew":
                    samples[400] = (g, a - 3001, *v)
                else:
                    samples[400:] = [(g + 20000, a + 20000, *v) for g, a, *v in samples[400:]]
                rows = list(estimate(samples))
                self.assertEqual(rows[399][1], "ready")
                self.assertEqual(rows[400][1:], ("rejected",) + ("",) * 9)
                self.assertEqual(rows[799][1], "calibrating")
                self.assertEqual(rows[800][1], "ready")

    def test_duplicate_and_reverse_time(self):
        x, y = list(fixture())[:2]
        for seq in ((x, x), (y, x), (x, (y[0], x[1], *y[2:])), ()):
            with self.assertRaises(ValueError):
                list(estimate(seq))

    def test_invalid_csv_is_never_published(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            path = root / "bad.csv"
            path.write_text("col\n1\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "columns"):
                list(read_samples(path))
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(COLUMNS)
                writer.writerow(next(fixture()))
                writer.writerow([10000, 9990, 0, 0, -1, 0, 0, "nan"])
            with self.assertRaisesRegex(ValueError, "line 3"):
                replay(path, root)
            self.assertFalse((root / "attitude.csv").exists())
