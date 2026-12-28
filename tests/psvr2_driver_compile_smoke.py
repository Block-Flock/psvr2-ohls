#!/usr/bin/env python3
"""Compile the PS VR2 C driver with real project headers and minimal features.

This is an object compilation check, not a linked Monado build. It requires a
C compiler, pkg-config, and libusb development headers. Use --libusb-include
to provide the directory containing libusb.h when pkg-config is unavailable.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def render_config(template: str) -> str:
    def replace_line(line: str) -> str:
        match = re.match(r"\s*#cmakedefine01\s+([A-Za-z_][A-Za-z0-9_]*)", line)
        if match:
            return f"#define {match.group(1)} 0"
        match = re.match(r"\s*#cmakedefine\s+([A-Za-z_][A-Za-z0-9_]*)", line)
        if match:
            return f"#undef {match.group(1)}"
        return re.sub(r"@[A-Za-z0-9_]+@", "", line)
    return "\n".join(map(replace_line, template.splitlines())) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="cc")
    parser.add_argument("--libusb-include", type=Path)
    parser.add_argument("--cflags", default="")
    args = parser.parse_args()
    if args.libusb_include:
        libusb_flags = ["-I", str(args.libusb_include)]
    else:
        libusb_flags = shlex.split(subprocess.check_output(
            ["pkg-config", "--cflags", "libusb-1.0"], text=True))

    with tempfile.TemporaryDirectory() as temp:
        generated = Path(temp) / "xrt"
        generated.mkdir()
        for name in ("xrt_config_build.h", "xrt_config_have.h"):
            template = ROOT / "src/xrt/include/xrt" / (name + ".cmake_in")
            (generated / name).write_text(render_config(template.read_text()))
        flags = [args.cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-Wno-unused-parameter", "-D_GNU_SOURCE", "-I", temp,
                 "-I", str(ROOT / "src/xrt/include"),
                 "-I", str(ROOT / "src/xrt/auxiliary"),
                 "-I", str(ROOT / "src/xrt/tracking"),
                 "-I", str(ROOT / "src/xrt/drivers/psvr2"),
                 "-I", str(ROOT / "src/xrt/drivers/pssense")]
        flags += libusb_flags + shlex.split(args.cflags)
        sources = ("psvr2/psvr2.c", "psvr2/psvr2_eye.c", "psvr2/psvr2_see_through.c", "pssense/pssense_driver.c")
        for source in sources:
            subprocess.run(flags + ["-c", str(ROOT / "src/xrt/drivers" / source),
                                    "-o", str(Path(temp) / (Path(source).name + ".o"))], check=True)
    print("PS VR2 and Sense driver C object compilation: OK")


if __name__ == "__main__":
    main()
