#!/usr/bin/env python3
# Copyright 2026, Monado contributors
# SPDX-License-Identifier: BSL-1.0
"""Run the real see-through worker against a mock headset.

Needs a C compiler, pkg-config and the libusb development headers.
"""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

from psvr2_driver_compile_smoke import ROOT, render_config

MAIN = r"""
#undef NDEBUG
#include <assert.h>
#include <stdatomic.h>
#include <string.h>
#include "os/os_time.h"
#include "util/u_time.h"
#include "psvr2.h"

static atomic_int sends, on, failures, jumps;

/* Only what the worker needs from the rest of the driver and aux_util. */
bool debug_get_bool_option(const char *name, bool _default)
{
	const char *v = getenv(name);
	return v == NULL ? _default : v[0] == '1';
}
void u_log(const char *file, int line, const char *func, enum u_logging_level level, const char *format, ...)
{
	(void)file; (void)line; (void)func; (void)level; (void)format;
}
void psvr2_expect_slam_jump(struct psvr2_hmd *hmd, bool about_to_switch)
{
	(void)hmd;
	assert(about_to_switch == (atomic_fetch_add(&jumps, 1) % 2 == 0));
}
bool send_psvr2_control(struct psvr2_hmd *hmd, uint16_t id, uint8_t sub, uint8_t *data, uint32_t len)
{
	(void)hmd;
	assert(id == 0x17 && sub == 1 && len == 2 && data[0] <= 1 && data[1] == 3);
	atomic_fetch_add(&sends, 1);
	if (atomic_load(&failures) > 0) {
		atomic_fetch_sub(&failures, 1);
		return false;
	}
	atomic_store(&on, data[0]);
	return true;
}

static void settle(int want_sends, int want_on)
{
	for (int i = 0; i < 1000 && atomic_load(&sends) < want_sends; i++) {
		os_nanosleep(U_TIME_1MS_IN_NS);
	}
	os_nanosleep(U_TIME_1MS_IN_NS * 20); /* Catches any extra sends. */
	assert(atomic_load(&sends) == want_sends && atomic_load(&on) == want_on);
}

int main(int argc, char **argv)
{
	(void)argv;
	static struct psvr2_hmd hmd;
	assert(psvr2_see_through_start(&hmd));
	if (argc > 1) { /* Disabled, so nothing may ever be sent. */
		assert(!psvr2_see_through_enabled(&hmd));
		psvr2_see_through_handle_status(&hmd, false, true);
		psvr2_see_through_handle_status(&hmd, true, true);
		psvr2_see_through_toggle(&hmd);
		psvr2_see_through_stop(&hmd);
		psvr2_see_through_destroy(&hmd);
		assert(atomic_load(&sends) == 0);
		return 0;
	}
	assert(psvr2_see_through_enabled(&hmd));

	psvr2_see_through_handle_status(&hmd, true, true); /* Held at startup. */
	settle(0, 0);
	psvr2_see_through_handle_status(&hmd, false, true);
	psvr2_see_through_handle_status(&hmd, true, true);
	settle(1, 1);
	assert(atomic_load(&jumps) == 2); /* Before and after sending. */
	psvr2_see_through_handle_status(&hmd, true, true); /* Still held. */
	settle(1, 1);
	psvr2_see_through_handle_status(&hmd, false, true);
	psvr2_see_through_handle_status(&hmd, true, true);
	settle(2, 0);
	psvr2_see_through_toggle(&hmd);
	settle(3, 1);
	psvr2_see_through_handle_status(&hmd, false, false); /* Taken off. */
	settle(4, 0);

	atomic_store(&failures, 2); /* Recovers on the third attempt. */
	psvr2_see_through_toggle(&hmd);
	settle(7, 1);
	atomic_store(&failures, 3); /* Gives up, still on, and the next press retries. */
	psvr2_see_through_toggle(&hmd);
	settle(10, 1);
	psvr2_see_through_toggle(&hmd);
	settle(11, 0);

	atomic_store(&failures, 3); /* An "on" that failed may still have arrived. */
	psvr2_see_through_toggle(&hmd);
	settle(14, 0);
	psvr2_see_through_stop(&hmd);
	assert(atomic_load(&sends) == 15 && atomic_load(&on) == 0);

	/* A late status report between stop and destroy must be harmless. */
	psvr2_see_through_handle_status(&hmd, false, true);
	psvr2_see_through_handle_status(&hmd, true, true);
	psvr2_see_through_destroy(&hmd);
	assert(atomic_load(&sends) == 15);
	return 0;
}
"""

with tempfile.TemporaryDirectory() as directory:
    temp = Path(directory)
    (temp / "xrt").mkdir()
    for name in ("xrt_config_build.h", "xrt_config_have.h"):
        template = ROOT / "src/xrt/include/xrt" / (name + ".cmake_in")
        (temp / "xrt" / name).write_text(render_config(template.read_text()))
    (temp / "main.c").write_text(MAIN)
    xrt = ROOT / "src/xrt"
    command = ["cc", "-std=gnu11", "-O2", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
               "-D_GNU_SOURCE", "-I", str(temp)]
    for include in ("include", "auxiliary", "tracking", "drivers/psvr2"):
        command += ["-I", str(xrt / include)]
    command += shlex.split(subprocess.check_output(["pkg-config", "--cflags", "libusb-1.0"], text=True))
    command += shlex.split(os.environ.get("EXTRA_CFLAGS", ""))
    command += [str(temp / "main.c"), str(xrt / "drivers/psvr2/psvr2_see_through.c"),
                "-pthread", "-lm", "-o", str(temp / "test")]
    subprocess.run(command, check=True)
    env = dict(os.environ)
    env.pop("PSVR2_SEE_THROUGH", None)
    subprocess.run([str(temp / "test")], check=True, timeout=30, env=env)
    env["PSVR2_SEE_THROUGH"] = "0"
    subprocess.run([str(temp / "test"), "off"], check=True, timeout=30, env=env)
print("PS VR2 see-through: OK")
