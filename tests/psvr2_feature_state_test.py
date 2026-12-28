#!/usr/bin/env python3
"""Exercise feature enablement and lock release with a mocked device."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
source = (root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
start = source.index("static xrt_result_t\npsvr2_begin_feature(")
end = source.index("\nstatic struct xrt_binding_input_pair vive_pro_inputs_psvr2", start)
prefix = '#include <assert.h>\n#include <stdbool.h>\ntypedef int xrt_result_t;\n#define XRT_SUCCESS 0\n#define XRT_ERROR_FEATURE_NOT_SUPPORTED -1\nenum xrt_device_feature_type { XRT_DEVICE_FEATURE_EYE_TRACKING, XRT_DEVICE_FEATURE_FACE_TRACKING, BAD };\nstruct xrt_device { int unused; };\nstruct psvr2_hmd { struct xrt_device base; bool eye_feature_enabled, face_feature_enabled; struct { int data_mutex; bool want_enabled; } et_data; };\nstatic struct psvr2_hmd *psvr2_hmd(struct xrt_device *x) { return (struct psvr2_hmd *)x; }\nstatic int locked;\nstatic void os_mutex_lock(int *m) { (void)m; assert(!locked); locked=1; }\nstatic void os_mutex_unlock(int *m) { (void)m; assert(locked); locked=0; }\n'
suffix = '\nint main(void) { struct psvr2_hmd h = {0};\nassert(psvr2_begin_feature(&h.base, XRT_DEVICE_FEATURE_EYE_TRACKING) == 0 && h.et_data.want_enabled && !locked);\nassert(psvr2_begin_feature(&h.base, XRT_DEVICE_FEATURE_FACE_TRACKING) == 0);\nassert(psvr2_end_feature(&h.base, XRT_DEVICE_FEATURE_EYE_TRACKING) == 0 && h.et_data.want_enabled);\nassert(psvr2_end_feature(&h.base, XRT_DEVICE_FEATURE_FACE_TRACKING) == 0 && !h.et_data.want_enabled);\nassert(psvr2_begin_feature(&h.base, BAD) == -1 && !locked);\nassert(psvr2_end_feature(&h.base, BAD) == -1 && !locked); return 0; }\n'
with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "feature.c"
    binary = Path(directory) / "feature"
    test.write_text(prefix + source[start:end] + suffix)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", str(test), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PS VR2 eye/face feature state: OK")
