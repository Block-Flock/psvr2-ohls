// Copyright 2026, Block-Flock.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Destroys the lighthouse devices while the driver keeps updating them.
 *
 * The driver is made up, see steamvr_lh_fake_driver.cpp. It aborts if it is not shut down in the right order. The test
 * always loads that one, so that it never touches real devices.
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_system.h"

#include "os/os_time.h"
#include "util/u_time.h"

#include "steamvr_lh/steamvr_lh_interface.h"

#include <stdio.h>
#include <stdlib.h>


int
main(void)
{
	setenv("OPENHOUSE_PATH", FAKE_DRIVER_DIR, 1);
	setenv("LH_DISCOVER_WAIT_MS", "200", 1);
	unsetenv("LH_LOAD_SLIMEVR");

	struct xrt_prober xp = {0};
	struct xrt_system_devices *xsysd = NULL;

	const xrt_result_t xret = steamvr_lh_create_devices(&xp, &xsysd);
	if (xret != XRT_SUCCESS || xsysd == NULL) {
		printf("FAIL: could not create the devices (%d)\n", xret);
		return 1;
	}

	const size_t count = xsysd->static_xdev_count;
	for (size_t i = 0; i < count; i++) {
		xrt_device_update_inputs(xsysd->static_xdevs[i]);
	}
	if (count != 4) {
		printf("FAIL: %zu devices instead of 4\n", count);
		return 1;
	}

	// One at a time, as the PS VR2 builder's system does it. The others must still be safe to use after the first.
	for (size_t i = 0; i < count; i++) {
		xrt_device_destroy(&xsysd->static_xdevs[i]);
		os_nanosleep(U_TIME_1MS_IN_NS * 5);
		for (size_t j = i + 1; j < count; j++) {
			xrt_device_update_inputs(xsysd->static_xdevs[j]);
		}
	}
	xrt_system_devices_destroy(&xsysd);

	printf("OK\n");
	return 0;
}
