#!/usr/bin/env python3
"""Compile the real Sense driver with fake HID and feed synthetic reports."""
from pathlib import Path
import argparse
import shlex
import subprocess
import tempfile
from psvr2_driver_compile_smoke import render_config

root = Path(__file__).resolve().parents[1]
p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--cc", default="cc")
p.add_argument("--cflags", default="")
a = p.parse_args()
with tempfile.TemporaryDirectory() as directory:
    generated = Path(directory) / "xrt"
    generated.mkdir()
    for name in ("xrt_config_build.h", "xrt_config_have.h"):
        template = root / "src/xrt/include/xrt" / (name + ".cmake_in")
        (generated / name).write_text(render_config(template.read_text()))
    binary = Path(directory) / "sense-input-test"
    command = [a.cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-parameter", "-Wno-unused-function", "-D_GNU_SOURCE",
               "-ffunction-sections", "-fdata-sections", "-I", directory,
               "-I", str(root / "src/xrt/include"), "-I", str(root / "src/xrt/auxiliary"),
               "-I", str(root / "src/xrt/tracking"),
               "-I", str(root / "src/xrt/drivers/pssense")]
    command += shlex.split(a.cflags)
    command += [str(root / "tests/pssense_input_integration.c"), "-Wl,--gc-sections",
                "-pthread", "-lm", "-o", str(binary)]
    subprocess.run(command, check=True)
    subprocess.run([str(binary)], check=True)
print("PS Sense synthetic HID packet integration: OK")
