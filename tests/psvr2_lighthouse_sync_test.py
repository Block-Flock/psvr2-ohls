#!/usr/bin/env python3
"""Build and run tests_psvr2_lighthouse_sync.cpp without the rest of Monado, one process per test case."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]

LOG_STUB = """
#include "util/u_logging.h"
#include <cstdarg>
#include <cstdio>
extern "C" void
u_log(const char *, int, const char *, enum u_logging_level, const char *format, ...)
{
	va_list args;
	va_start(args, format);
	vprintf(format, args);
	va_end(args);
	printf("\\n");
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as temp:
        out = Path(temp)
        (out / "xrt").mkdir()
        for name in ("xrt_config_build.h", "xrt_config_have.h"):
            (out / "xrt" / name).write_text("")
        (out / "log.cpp").write_text(LOG_STUB)

        flags = ["c++", "-std=c++20", "-O2", "-D_GNU_SOURCE", "-I", temp,
                 "-I", str(ROOT / "src/xrt/include"), "-I", str(ROOT / "src/xrt/auxiliary"),
                 "-I", str(ROOT / "src/xrt/drivers"),
                 "-isystem", str(ROOT / "src/external/questlhsync"),
                 "-isystem", str(ROOT / "src/external/Catch2")]
        strict = ["-Wall", "-Wextra", "-Werror"]
        sources = {
            ROOT / "src/external/Catch2/catch_amalgamated.cpp": [],
            ROOT / "src/external/questlhsync/sync.cpp": ["-w"],
            ROOT / "src/xrt/drivers/psvr2/psvr2_lighthouse_sync.cpp": strict,
            ROOT / "tests/tests_psvr2_lighthouse_sync.cpp": strict,
            out / "log.cpp": strict,
        }

        def build(item: tuple[Path, list[str]]) -> str:
            source, extra = item
            obj = out / (source.stem + ".o")
            subprocess.run(flags + extra + ["-c", str(source), "-o", str(obj)], check=True)
            return str(obj)

        binary = str(out / "test")
        with ThreadPoolExecutor(os.cpu_count()) as pool:
            objects = list(pool.map(build, sources.items()))
            subprocess.run(["c++", *objects, "-o", binary, "-lpthread", "-lrt"], check=True)

            listing = subprocess.check_output([binary, "--list-tests", "--verbosity", "quiet"], text=True)
            names = [line.strip() for line in listing.splitlines() if line.strip().startswith("PSVR2")]
            assert names, listing
            results = list(pool.map(
                lambda name: subprocess.run([binary, name], text=True, stdout=subprocess.PIPE,
                                            stderr=subprocess.STDOUT, timeout=900), names))

    failed = False
    for name, result in zip(names, results):
        print(f"{'ok' if result.returncode == 0 else 'FAILED'}: {name}")
        if result.returncode != 0:
            failed = True
            print(result.stdout)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
