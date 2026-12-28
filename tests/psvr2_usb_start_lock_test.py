#!/usr/bin/env python3
# Copyright 2026, Block-Flock.
# SPDX-License-Identifier: BSL-1.0
"""Check that starting USB never waits for the headset while holding the USB lock.

While a synchronous libusb call waits, callbacks run on that thread or on the
event thread, and they take the USB lock. Holding it across such a call freezes
the driver as soon as the headset sends a status report at the wrong moment.
"""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
driver = root / "src/xrt/drivers/psvr2"
source = (driver / "psvr2.c").read_text()


def function(name: str, head: str) -> str:
    start = source.index(f"\n{head}\n{name}(")
    return source[start:source.index("\n}\n", start) + 3]


prefix = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#define NUM_CAM_XFERS 2
#define CLAMP(x, a, b) ((x) < (a) ? (a) : (x) > (b) ? (b) : (x))
#define LIBUSB_ENDPOINT_IN 0x80
#define LIBUSB_TRANSFER_FREE_BUFFER 1
enum { PSVR2_STATUS_ENDPOINT, PSVR2_CAMERA_ENDPOINT, PSVR2_SLAM_ENDPOINT, PSVR2_LD_ENDPOINT, PSVR2_RP_ENDPOINT,
       PSVR2_VD_ENDPOINT };
enum { USB_STATUS_XFER_SIZE = 8, USB_CAM_MODE10_XFER_SIZE = 8, USB_SLAM_XFER_SIZE = 8, USB_LD_XFER_SIZE = 8,
       USB_RP_XFER_SIZE = 8, USB_VD_XFER_SIZE = 8 };
enum psvr2_camera_mode { PSVR2_CAMERA_MODE_OFF = 0, PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4 = 0x10 };
struct libusb_transfer { void *user_data; int flags; };
struct psvr2_hmd {
	int usb_thread, usb_complete, usb_active_xfers;
	void *dev, *lighthouse_sync;
	bool camera_enable;
	enum psvr2_camera_mode camera_mode;
	struct libusb_transfer *status_xfer, *camera_xfers[NUM_CAM_XFERS], *slam_xfer, *led_detector_xfer,
	    *relocalizer_xfer, *vd_xfer, *gaze_xfer;
};
static int locks, submitted, waited;
static void os_thread_helper_lock(int *p) { (void)p; assert(locks++ == 0); }
static void os_thread_helper_unlock(int *p) { (void)p; assert(--locks == 0); }
static struct libusb_transfer *libusb_alloc_transfer(int n) { (void)n; return calloc(1, sizeof(struct libusb_transfer)); }
static int libusb_submit_transfer(struct libusb_transfer *x) { assert(x != NULL && locks == 1); submitted++; return 0; }
#define fill(x, dev, ep, buf, size, cb, user, timeout) ((void)(dev), (void)(size), free(buf), (x)->user_data = (user))
#define libusb_fill_interrupt_transfer fill
#define libusb_fill_bulk_transfer fill
#define PSVR2_ERROR(h, ...) ((void)(h), assert(!"error"))
#define PSVR2_WARN(h, ...) ((void)(h))
static long debug_get_num_option_psvr2_camera_mode(void) { return PSVR2_CAMERA_MODE_BOTTOM_SBS_BC4; }
static bool debug_get_bool_option_psvr2_vi_large_transfers(void) { return false; }
static bool debug_get_bool_option_psvr2_vd_large_transfers(void) { return false; }
/* The calls that wait for the headset. */
static bool set_camera_mode(struct psvr2_hmd *h, enum psvr2_camera_mode m) { (void)h; (void)m; assert(locks == 0); waited++; return true; }
int psvr2_usb_submit(struct psvr2_hmd *hmd, struct libusb_transfer *xfer);
static int psvr2_start_gaze_tracking(struct psvr2_hmd *h) { assert(locks == 0); waited++; h->gaze_xfer = libusb_alloc_transfer(0); return psvr2_usb_submit(h, h->gaze_xfer); }
/* Used by the lighthouse sync, where that is part of the driver. */
__attribute__((unused)) static long debug_get_num_option_psvr2_lighthouse_sync_exposure_us(void) { return 1000; }
__attribute__((unused)) static bool set_led_detector_exposure(struct psvr2_hmd *h, uint32_t us) { (void)h; (void)us; assert(locks == 0); return true; }
"""
main = r"""
int main(void)
{
	int sync = 0;
	struct psvr2_hmd h = {.lighthouse_sync = &sync};
	assert(psvr2_usb_start(&h));
	assert(locks == 0 && waited == 2);
	assert(submitted == NUM_CAM_XFERS + 6 && h.usb_active_xfers == submitted);
	return 0;
}
"""
code = prefix + function("psvr2_usb_submit", "int") + function("psvr2_usb_start", "static bool") + main
with tempfile.TemporaryDirectory() as directory:
    test, binary = Path(directory) / "start.c", Path(directory) / "start"
    test.write_text(code)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-O1", str(test), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)

eye = (driver / "psvr2_eye.c").read_text()
start = eye.index("\npsvr2_start_gaze_tracking(")
gaze = eye[start:eye.index("\n}\n", start)]
assert gaze.index("psvr2_usb_submit(") > gaze.index("m_relation_history_create(")
assert gaze.index("psvr2_usb_submit(") > gaze.rindex("m_filter_euro_vec3_init(")
print("PS VR2 USB start locking: OK")
