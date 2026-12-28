#!/usr/bin/env python3
"""Compile the actual transfer accounting functions with a mocked libusb boundary."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "src/xrt/drivers/psvr2/psvr2.c").read_text()
start = source.index("bool\npsvr2_usb_xfer_continue(")
end = source.index("\nstatic void LIBUSB_CALL\nstatus_xfer_cb", start)
prefix = '#include <assert.h>\n#include <stdbool.h>\nenum { LIBUSB_TRANSFER_COMPLETED, LIBUSB_TRANSFER_OVERFLOW, LIBUSB_TRANSFER_ERROR, LIBUSB_TRANSFER_TIMED_OUT, LIBUSB_TRANSFER_CANCELLED, LIBUSB_TRANSFER_STALL, LIBUSB_TRANSFER_NO_DEVICE };\nstruct psvr2_hmd { int usb_thread, usb_complete, usb_active_xfers; };\nstruct libusb_transfer { void *user_data; int status; };\nstatic int result, signals, locks, errors;\nstatic int libusb_submit_transfer(struct libusb_transfer *x) { (void)x; return result; }\nstatic void os_thread_helper_lock(int *p) { (void)p; assert(locks++ == 0); }\nstatic void os_thread_helper_unlock(int *p) { (void)p; assert(--locks == 0); }\nstatic void os_thread_helper_signal_locked(int *p) { (void)p; assert(locks == 1); signals++; }\n#define PSVR2_ERROR(h, ...) ((void)(h), errors++)\n#define PSVR2_TRACE(h, ...) ((void)(h), (void)type)\n'
suffix = '\nint main(void) { struct psvr2_hmd h = {0, 0, 2}; struct libusb_transfer x = {&h, LIBUSB_TRANSFER_COMPLETED};\nassert(psvr2_usb_xfer_continue(&x, "test")); result=0; psvr2_usb_resubmit(&x); assert(h.usb_active_xfers == 2 && signals == 0);\nresult=-4; psvr2_usb_resubmit(&x); assert(h.usb_active_xfers == 1 && signals == 1 && errors == 1);\nh.usb_complete=1; assert(!psvr2_usb_xfer_continue(&x, "test")); assert(h.usb_active_xfers == 0 && signals == 2);\nh.usb_active_xfers=1; x.status=LIBUSB_TRANSFER_CANCELLED; assert(!psvr2_usb_xfer_continue(&x, "test")); assert(h.usb_active_xfers == 0 && signals == 3 && locks == 0); return 0; }\n'
with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "lifecycle.c"
    binary = Path(directory) / "lifecycle"
    test.write_text(prefix + source[start:end] + suffix)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", str(test), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("PS VR2 USB transfer accounting: OK")
