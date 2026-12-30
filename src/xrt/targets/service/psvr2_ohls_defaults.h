// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The settings psvr2-ohls runs with, unless the environment says otherwise.
 *
 * Everything here is a normal environment variable. Set one yourself, for example under "Environment Variables" of an
 * Envision profile, and yours is used.
 *
 * @ingroup ipc
 */

#pragma once

#include "xrt/xrt_config_os.h"

#ifdef XRT_OS_LINUX

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

static const struct
{
	const char *name;
	const char *value;
} psvr2_ohls_defaults[] = {
    // Line the lighthouse devices up with the headset.
    {"PSVR2_LIGHTHOUSE_SYNC", "1"},
    {"PSVR2_LH_LOCK_FREEZE", "1"},
    {"PSVR2_LH_AUTO_LEVEL", "0"},
    {"PSVR2_LH_RECOVERY", "shadow"},
    {"PSVR2_LH_ASYNC_SOLVER", "1"},
    {"PSVR2_LH_COMMON_REBASE", "1"},

    // Controllers and trackers get this long to show up.
    {"LH_DISCOVER_WAIT_MS", "10000"},

    // Body tracking from SlimeVR, if its server is running.
    {"PSVR2_SOLARXR_ENABLE", "1"},

    // Render resolution, in percent of the panels'. Lower it if games are slow.
    {"XRT_COMPOSITOR_SCALE_PERCENTAGE", "155"},

    // The headset's own camera view stays off when nothing is shown.
    {"PSVR2_SEE_THROUGH", "0"},

    // Says how far the alignment is.
    {"PSVR2_LOG", "info"},
};

/*!
 * Has to be called before other threads start, and before any option is read.
 */
static inline void
psvr2_ohls_set_defaults(void)
{
	for (size_t i = 0; i < sizeof(psvr2_ohls_defaults) / sizeof(psvr2_ohls_defaults[0]); i++) {
		setenv(psvr2_ohls_defaults[i].name, psvr2_ohls_defaults[i].value, 0);
	}

	// Eye camera pictures for face tracking software. Only this user can read that folder.
	const char *runtime_dir = getenv("XDG_RUNTIME_DIR");
	if (runtime_dir != NULL && runtime_dir[0] == '/') {
		char path[4096];
		int n = snprintf(path, sizeof(path), "%s/psvr2-gaze.bin", runtime_dir);
		if (n > 0 && (size_t)n < sizeof(path)) {
			setenv("PSVR2_GAZE_SHARE_PATH", path, 0);
		}
	}
}

#else

static inline void
psvr2_ohls_set_defaults(void)
{}

#endif
