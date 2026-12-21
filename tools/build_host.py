"""Compile portable core + synchronous mock devices, isolated from the board."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FLAGS = ["-std=c11", "-pedantic", "-Wall", "-Wextra", "-Werror", "-O2", "-Ifirmware/core"]


def compiler():
    name = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang") or shutil.which("cc")
    if not name:
        raise RuntimeError("Install a native C11 compiler or set CC")
    return name


def compile_c(target, sources, extra=()):
    target.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([compiler(), *FLAGS, *extra, *sources, "-lm", "-o", os.path.relpath(target, ROOT)],
                   cwd=ROOT, check=True, timeout=120)


def core():
    return sorted(str(p.relative_to(ROOT)) for p in (ROOT/"firmware/core").glob("*.c"))


def shared():
    sources = [*core(), "tests/rig.c"]
    digest = hashlib.sha256(repr((FLAGS, compiler(), sys.platform)).encode())
    for path in sorted([ROOT/f for f in sources] + list((ROOT/"firmware/core").glob("*.h"))
                       + [ROOT/"config/simulation.h"]):
        digest.update(path.read_bytes())
    suffix = ".dll" if os.name == "nt" else ".so"
    target = ROOT/"build"/("rig-" + digest.hexdigest()[:16] + suffix)
    if not target.exists():
        tmp = target.with_name(str(os.getpid()) + target.name)
        compile_c(tmp, sources, ["-shared"] if os.name == "nt" else ["-shared", "-fPIC"])
        try:
            tmp.replace(target)
        except PermissionError:
            if not target.exists():
                raise
            tmp.unlink()
    return target


if __name__ == "__main__":
    print(shared())
