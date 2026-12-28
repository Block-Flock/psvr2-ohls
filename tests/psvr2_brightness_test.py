#!/usr/bin/env python3
"""Test the real brightness conversion and setter using a mock USB boundary."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
s = (root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
a = s.index("bool\nset_brightness(")
b = s.index("\nbool\nget_firmware_info(", a)
c = s.index("static xrt_result_t\npsvr2_set_brightness(")
d = s.index("\n/* The Toolkit dispatcher", c)
prefix = '#include <assert.h>\n#include <stdbool.h>\n#include <stdint.h>\n#include <math.h>\n#define CLAMP(x, lo, hi) ((x)<(lo)?(lo):((x)>(hi)?(hi):(x)))\n#define PSVR2_REPORT_ID_SET_BRIGHTNESS 0x12\n#define XRT_ERROR_OUTPUT_REQUEST_FAILURE -1\n#define XRT_SUCCESS 0\n#define PSVR2_ERROR(...) ((void)0)\ntypedef int xrt_result_t;\nstruct xrt_device { int unused; };\nstruct psvr2_hmd { struct xrt_device base; int data_lock; float brightness; };\nstatic struct psvr2_hmd *psvr2_hmd(struct xrt_device *x) {return (struct psvr2_hmd *)x;}\nstatic int locked, send_ok=1; static uint8_t sent;\nstatic void os_mutex_lock(int *p) {(void)p; assert(!locked); locked=1;}\nstatic void os_mutex_unlock(int *p) {(void)p; assert(locked); locked=0;}\nstatic bool send_psvr2_control(struct psvr2_hmd *h, int id, int sub, uint8_t *p, unsigned n) {\n (void)h; assert(id==0x12 && sub==1 && n==1); sent=*p; return send_ok; }\n'
suffix = '\nint main(void) {struct psvr2_hmd h={0};\nassert(psvr2_set_brightness(&h.base, 2.0f, false)==0 && sent==31 && h.brightness==1.0f);\nassert(psvr2_set_brightness(&h.base, -0.25f, true)==0 && sent==23 && h.brightness==0.75f);\nassert(psvr2_set_brightness(&h.base, -10.0f, true)==0 && sent==0 && h.brightness==0.0f);\nassert(psvr2_set_brightness(&h.base, NAN, false)==-1 && h.brightness==0.0f);\nsend_ok=0; assert(psvr2_set_brightness(&h.base, 0.5f, false)==-1 && h.brightness==0.0f && !locked);\nreturn 0;}\n'
with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "test.c"
    binary = Path(directory) / "test"
    test.write_text(prefix + s[a:b] + s[c:d] + suffix)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", str(test), "-lm", "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PS VR2 brightness: OK")
