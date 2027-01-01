"""Exercise the STM32 dependency stage with tiny local, checksum-pinned inputs."""
from hashlib import sha256
from pathlib import Path
import tempfile
import threading
import unittest
from unittest import mock

from firmware import build


class ArmStaging(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.out = self.root / "build" / "arm"
        self.cache = self.root / "deps-cache"
        self.manifest = self.root / "deps.sha256"
        for name, value in (("HERE", self.root), ("OUT", self.out)):
            patch = mock.patch.object(build, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        lines = []
        for i in range(16):
            name = f"core/dir/header_{i}.h"
            data = f"fixture {i}".encode()
            f = self.cache / "deps" / name
            f.parent.mkdir(exist_ok=True, parents=True)
            f.write_bytes(data)
            lines.append(f"{sha256(data).hexdigest()}  {name}\n")
        self.manifest.write_text("".join(lines), encoding="ascii")

    def test_only_owner_creates_shared_parents(self):
        origin = Path.mkdir
        owner = threading.current_thread()

        def guarded(f, *args, **kwargs):
            if threading.current_thread() is not owner and not f.exists():
                raise PermissionError("simulated shared parent creation race")
            return origin(f, *args, **kwargs)

        with mock.patch.object(Path, "mkdir", guarded):
            build.prepare(self.cache, False)
        self.assertEqual(len(list(self.out.rglob("*.h"))), 16)

    def test_reject_repeated_destinations_before_staging(self):
        lines = self.manifest.read_text(encoding="ascii")
        self.manifest.write_text(lines + lines, encoding="ascii")
        with self.assertRaisesRegex(SystemExit, "manifest"):
            build.prepare(self.cache, False)
        self.assertFalse(self.out.exists())

    def test_assembly_checks_the_copied_bytes(self):
        def corrupt(_src, dst):
            dst.write_bytes(b"truncated")

        with mock.patch.object(build.shutil, "copyfile", side_effect=corrupt):
            with self.assertRaisesRegex(SystemExit, "SHA-256"):
                build.prepare(self.cache, False)

    def test_corrupt_input_does_not_fall_back_to_network(self):
        (self.cache / "deps/core/dir/header_0.h").write_bytes(b"wrong")
        with mock.patch.object(build.subprocess, "run") as external:
            with self.assertRaisesRegex(SystemExit, "SHA-256"):
                build.prepare(self.cache, False)
            external.assert_not_called()
