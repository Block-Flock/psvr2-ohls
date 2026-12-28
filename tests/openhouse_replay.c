// Copyright 2026, Block-Flock.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs the PS VR2 builder with OpenHouse replaying a recording.
 *
 * No headset, base station or SteamVR is needed. Usage:
 *
 *   OPENHOUSE_PATH=/path/to/openhouse-linux-x64 LH_REPLAY=/path/to/input.lhraw openhouse_replay [seconds]
 *
 * Exits with 0 if at least one lighthouse device had a tracked position.
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_session.h"
#include "xrt/xrt_space.h"
#include "xrt/xrt_system.h"

#include "math/m_api.h"
#include "os/os_time.h"
#include "util/u_misc.h"
#include "cjson/cJSON.h"

#include "target_builder_interface.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>


static xrt_result_t
lock_list(struct xrt_prober *xp, struct xrt_prober_device ***out_devices, size_t *out_device_count)
{
	*out_devices = NULL;
	*out_device_count = 0;
	return XRT_SUCCESS;
}

static xrt_result_t
unlock_list(struct xrt_prober *xp, struct xrt_prober_device ***devices)
{
	*devices = NULL;
	return XRT_SUCCESS;
}

static xrt_result_t
push_event(struct xrt_session_event_sink *xses, const union xrt_session_event *xse)
{
	return XRT_SUCCESS;
}

int
main(int argc, char **argv)
{
	const double seconds = argc > 1 ? atof(argv[1]) : 20.0;

	// A prober that finds nothing, so no real hardware is touched by Monado itself.
	struct xrt_prober xp = {0};
	xp.lock_list = lock_list;
	xp.unlock_list = unlock_list;

	struct xrt_session_event_sink broadcast = {.push_event = push_event};
	cJSON *config = cJSON_CreateObject();

	struct xrt_builder *xb = t_builder_psvr2_create();
	struct xrt_system_devices *xsysd = NULL;
	struct xrt_space_overseer *xso = NULL;

	xrt_result_t xret = xrt_builder_open_system(xb, config, &xp, &broadcast, &xsysd, &xso);
	if (xret != XRT_SUCCESS || xsysd == NULL) {
		printf("FAIL: could not open the system (%d)\n", xret);
		return 1;
	}

	const size_t count = xsysd->static_xdev_count;
	uint32_t tracked[XRT_SYSTEM_MAX_DEVICES] = {0};
	uint32_t total = 0;
	struct xrt_vec3 last[XRT_SYSTEM_MAX_DEVICES] = {0};
	float max_step[XRT_SYSTEM_MAX_DEVICES] = {0};

	const int64_t end_ns = os_monotonic_get_ns() + (int64_t)(seconds * U_TIME_1S_IN_NS);
	while (os_monotonic_get_ns() < end_ns) {
		total++;
		for (size_t i = 0; i < count; i++) {
			struct xrt_device *xdev = xsysd->static_xdevs[i];
			struct xrt_space_relation rel = XRT_SPACE_RELATION_ZERO;

			xrt_device_update_inputs(xdev);
			if (xdev->input_count == 0) {
				continue;
			}
			xrt_device_get_tracked_pose(xdev, xdev->inputs[0].name, os_monotonic_get_ns(), &rel);
			if ((rel.relation_flags & XRT_SPACE_RELATION_POSITION_TRACKED_BIT) == 0) {
				continue;
			}
			if (tracked[i] > 0) {
				struct xrt_vec3 d = {rel.pose.position.x - last[i].x, rel.pose.position.y - last[i].y,
				                     rel.pose.position.z - last[i].z};
				max_step[i] = fmaxf(max_step[i], sqrtf(d.x * d.x + d.y * d.y + d.z * d.z));
			}
			last[i] = rel.pose.position;
			tracked[i]++;
		}
		os_nanosleep(U_TIME_1MS_IN_NS * 10);
	}

	bool any = false;
	for (size_t i = 0; i < count; i++) {
		struct xrt_device *xdev = xsysd->static_xdevs[i];
		printf("%s (%s): tracked %u of %u, last position %.3f %.3f %.3f, largest step %.3f m\n", xdev->serial,
		       xdev->str, tracked[i], total, last[i].x, last[i].y, last[i].z, max_step[i]);
		any = any || tracked[i] > 0;
	}

	xrt_space_overseer_destroy(&xso);
	xrt_system_devices_destroy(&xsysd);
	xrt_builder_destroy(&xb);
	cJSON_Delete(config);

	printf("%s: %zu devices\n", any ? "OK" : "FAIL: nothing tracked", count);
	return any ? 0 : 1;
}
