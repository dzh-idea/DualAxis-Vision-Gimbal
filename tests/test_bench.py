"""Check the measured example's units and the absence of invented samples."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from tools.bench import ROOT, render, snapshots


class BenchRecord(unittest.TestCase):
    def test_sample_count_and_step_units(self):
        rows = snapshots(ROOT / "examples/bench-steps.csv")
        self.assertEqual(len(rows), 10)
        self.assertEqual(rows[-1]["t_ms"] - rows[0]["t_ms"], 7681)
        for field in ("TY", "TP"):
            self.assertEqual(max(r[field] for r in rows) - rows[0][field], 10)
            self.assertEqual(rows[0][field], rows[-1][field])
        with TemporaryDirectory() as folder:
            figure = Path(folder) / "plot.svg"
            render(rows, figure)
            tree = ElementTree.parse(figure)
            rings = tree.findall(".//{http://www.w3.org/2000/svg}circle")
            self.assertEqual(len(rings), 2 * len(rows) + 1)  # Two axes and one legend.
