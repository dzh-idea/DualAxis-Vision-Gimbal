import unittest
if __package__:
    from .profiles import CORNERS, scan, endurance, requirements, min_times
else:
    from profiles import CORNERS, scan, endurance, requirements, min_times


class ProfileTests(unittest.TestCase):
    def test_two_directed_rows(self):
        data = list(scan())
        self.assertEqual(len(data), 711)
        self.assertEqual([data[i][1:3] for i in (0, 310, 400, 710)], list(CORNERS))
        self.assertEqual(data[-1].time_s, 7.1)
        self.assertTrue(all(a.yaw_deg < b.yaw_deg for a, b in zip(data[:310], data[1:311])))
        self.assertTrue(all(a.yaw_deg > b.yaw_deg for a, b in zip(data[400:], data[401:])))
        for axis, total in [(1, 480), (2, 50)]:
            self.assertAlmostEqual(sum(abs(a[axis] - b[axis]) for a, b in zip(data, data[1:])), total)

    def test_cubic_limits(self):
        r = requirements()
        self.assertAlmostEqual(r[0][1], 360/3.1)
        self.assertAlmostEqual(r[1][2], 300/0.9**2)
        self.assertGreater(sum(min_times((6, 6), (500, 500))), 7.1)
        for bad in [((6, 6), (500, 500)), ((120, 100), (160, 300)),
                    ((float("nan"), 100), (500, 500))]:
            with self.assertRaises(ValueError):
                list(scan(limits=bad))
        self.assertEqual(len(list(scan(limits=((120, 100), (160, 400))))), 711)

    def test_endurance_is_independent(self):
        pts = list(endurance())
        self.assertEqual(len(pts), 416)
        self.assertEqual((pts[0].time_s, pts[-1].time_s), (0, 1200))
        self.assertTrue(all(b.time_s > a.time_s for a, b in zip(pts, pts[1:])))
        self.assertEqual(set((p.yaw_deg, p.pitch_deg) for p in pts),
                         {(-30, 10), (30, 10), (30, -10), (-30, -10)})


if __name__ == "__main__":
    unittest.main()
