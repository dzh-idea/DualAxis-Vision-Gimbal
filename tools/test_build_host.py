"""Compile and run with a non-ASCII temp directory, leaving the caller unchanged."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from tools.build_host import ROOT, compile_c


class HostToolchain(unittest.TestCase):
    def test_unicode_temp(self):
        build = ROOT / "build"
        build.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=build) as folder:
            work = Path(folder)
            scratch = work / "临时 文件"
            scratch.mkdir()
            exe = work / ("probe.exe" if os.name == "nt" else "probe")
            tmp = {k: str(scratch) for k in ("TMPDIR", "TEMP", "TMP")}
            with patch.dict(os.environ, tmp):
                compile_c(exe, ["firmware/core/f32c.c", "tests/test_f32c.c"])
                self.assertEqual({k: os.environ[k] for k in tmp}, tmp)
                subprocess.run([str(exe)], check=True, timeout=20)
