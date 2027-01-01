"""Verify the bundled STM32 sources, build offline and check the ARM image."""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
OUT = HERE / "build/arm"
REPOS = {
    "core": "ARM-software/CMSIS_5/5.9.0",
    "g4": "STMicroelectronics/cmsis-device-g4/v1.2.6",
    "hal": "STMicroelectronics/stm32g4xx-hal-driver/v1.2.5",
}
XPACK = "xpack-arm-none-eabi-gcc-13.3.1-1.1"
ZIP_URL = ("https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/"
           f"releases/download/v13.3.1-1.1/{XPACK}-win32-x64.zip")
ZIP_HASH = "49cda1bf01215f3df0613972d21f9fec3eb79dca82506365e7da2ff74b921733"
GCC_HASH = "26c908ce6d90f964bb51a84e93f39e51b4207fb88582cc266eb7b42403300c95"
MULTILIB = {
    "libgcc.a": "55e8a3956b41ad4cd35fc69c89c1193bc6fe5303fd4c46ee0d9b68fd375e927e",
    "libm.a": "07a01f1ea8a1a905a71682320396257ce0dc017603213a19c18e69b3848a6f77",
    "libc_nano.a": "8040b0dcf4ce996e9c6fd3e1e10d35fa4fafa4ce92725f8dc61b2479b9c9061c",
    "libg_nano.a": "8040b0dcf4ce996e9c6fd3e1e10d35fa4fafa4ce92725f8dc61b2479b9c9061c",
}


def checksum(path):
    digest = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def ensure(path, url, digest, fetch):
    if path.is_file():
        if checksum(path) == digest:
            return
        raise SystemExit(f"Wrong SHA-256. Inspect or use a fresh cache: {path}")
    if not fetch:
        raise SystemExit(f"Missing {path}. Run with --fetch first.")
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_suffix(path.suffix + ".part")
    subprocess.run(["curl", "-fsSL", "--proto", "=https", "--retry", "2",
                    "--connect-timeout", "20", "--max-time", "600", "-o", str(part), url],
                   check=True)
    if checksum(part) != digest:
        raise SystemExit(f"Unverified download: {part}")
    part.replace(path)


def prepare(cache, fetch):
    def stage(entry):
        digest, name = entry.split()
        repo, tail = name.split("/", 1)
        url = f"https://raw.githubusercontent.com/{REPOS[repo]}/{tail}"
        src = HERE / "vendor" / name
        if not src.is_file():
            # A partial checkout can use a previously prepared dependency
            # cache. A modified vendored source must always fail validation.
            src = cache / "deps" / name
        ensure(src, url, digest, fetch)
        dst = OUT / "deps" / name
        if src != dst:
            shutil.copyfile(src, dst)
            if checksum(dst) != digest:
                raise SystemExit(f"Staging SHA-256 mismatch: {dst}")

    entries = (HERE / "deps.sha256").read_text(encoding="ascii").splitlines()
    # Windows can return ACCESS_DENIED when multiple threads concurrently
    # create the same parent. Validate the complete list before writing it.
    names = set()
    directories = set()
    for entry in entries:
        fields = entry.split()
        if len(fields) != 2 or not re.fullmatch(r"[a-f0-9]{64}", fields[0]):
            raise SystemExit("Invalid dependency manifest entry")
        name = fields[1]
        parts = name.split("/")
        if (len(parts) < 2 or parts[0] not in REPOS or name.casefold() in names
                or not all(re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]*", s) for s in parts)):
            raise SystemExit(f"Invalid or repeated dependency manifest path: {name}")
        names.add(name.casefold())
        directories.add((OUT / "deps" / name).parent)
        if fetch:
            directories.add((cache / "deps" / name).parent)
    if not names:
        raise SystemExit("Empty dependency manifest")
    for directory in sorted(directories):
        directory.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(5) as jobs:
        list(jobs.map(stage, entries))
    print(f"Verified {len(entries)} files (including licenses and STM32 startup).", flush=True)


def verify(env):
    elf = OUT / "gimbal.elf"
    raw = (OUT / "gimbal.bin").read_bytes()
    header = elf.read_bytes()[:52]
    if (header[:6] != b"\x7fELF\x01\x01" or struct.unpack_from("<H", header, 18)[0] != 40
            or not struct.unpack_from("<I", header, 36)[0] & 0x400
            or not (OUT / "gimbal.map").stat().st_size):
        raise SystemExit("Missing little-endian ARM ELF32 hard-float image or link map")
    nm_tool = shutil.which("arm-none-eabi-nm", path=env["PATH"])
    if nm_tool is None:
        raise SystemExit("arm-none-eabi-nm missing from the ARM toolchain")
    nm = subprocess.check_output([nm_tool,
                                  "-n", "build/arm/gimbal.elf"], cwd=HERE, env=env)
    symbols = {}
    for line in nm.decode("ascii", "replace").splitlines():
        cols = line.split()
        if len(cols) == 3:
            symbols[cols[2]] = int(cols[0], 16)
    stack, reset = struct.unpack_from("<II", raw)
    if (symbols["g_pfnVectors"] != 0x08000000 or stack != 0x20018000
            or reset != (symbols["Reset_Handler"] | 1) or reset != struct.unpack_from("<I", header, 24)[0]
            or symbols["_ebss"] > symbols["_stack_limit"] or len(raw) > 512 * 1024):
        raise SystemExit("Invalid vectors or memory layout")
    irqs = {"USART1_IRQHandler": 37, "USART3_IRQHandler": 39, "LPUART1_IRQHandler": 91,
            "HardFault_Handler": -13}
    for handler, irq in irqs.items():
        addr = symbols[handler]
        entry = struct.unpack_from("<I", raw, 4 * (16 + irq))[0]
        if addr == symbols["Default_Handler"] or entry != (addr | 1):
            raise SystemExit(f"Missing interrupt handler: {handler}")
    print(f"Verified vectors, initial SP 0x{stack:08X}, reset 0x{reset:08X}, "
          f"{len(raw)} flash bytes, stack reserve 16384 bytes.")


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, default=HERE / "build/cache")
    p.add_argument("--fetch", action="store_true", help="recover absent LL and CMSIS files into the cache")
    p.add_argument("--prepare", action="store_true", help="only prepare dependencies")
    p.add_argument("--windows-gcc", action="store_true",
                   help="fetch verified xPack 13.3.1-1.1 into cache on Windows x64")
    args = p.parse_args()
    cache = args.cache.resolve()
    prepare(cache, args.fetch)
    env = os.environ.copy()
    options = []
    if os.name == "nt":
        bindir = cache / XPACK / "bin"
        if args.windows_gcc:
            archive = cache / "xpack.zip"
            ensure(archive, ZIP_URL, ZIP_HASH, True)
            if not (bindir / "arm-none-eabi-gcc.exe").exists():
                with ZipFile(archive) as z:
                    z.extractall(cache)
        if bindir.is_dir():
            if checksum(bindir / "arm-none-eabi-gcc.exe") != GCC_HASH:
                raise SystemExit("Local xPack GCC failed verification. Choose a fresh --cache.")
            env["PATH"] = str(bindir) + os.pathsep + env["PATH"]
            env.pop("GCC_EXEC_PREFIX", None)
            # Windows ld may misdecode a Chinese absolute compiler path, even
            # when the C compiler itself works. Stage only the required
            # Cortex-M4F libraries, using an ASCII path relative to firmware/.
            local = OUT / "multilib"
            local.mkdir(exist_ok=True)
            for name, digest in MULTILIB.items():
                prefix = "lib/gcc/arm-none-eabi/13.3.1" if name == "libgcc.a" else "arm-none-eabi/lib"
                src = bindir.parent / prefix / "thumb/v7e-m+fp/hard" / name
                if checksum(src) != digest:
                    raise SystemExit(f"Wrong xPack library checksum: {src}")
                shutil.copyfile(src, local / name)
            options.append("LOCAL_LIB=-Lbuild/arm/multilib")
    if args.prepare:
        return
    make = shutil.which("mingw32-make") or shutil.which("make")
    gcc = shutil.which("arm-none-eabi-gcc", path=env["PATH"])
    if not make or not gcc:
        raise SystemExit("Install GNU Make and GNU Arm Embedded GCC, or use --windows-gcc on Windows.")
    subprocess.run([gcc, "--version"], env=env, check=True)
    subprocess.run([make, "compile", *options], cwd=HERE, env=env, check=True, timeout=300)
    verify(env)


if __name__ == "__main__":
    main()
