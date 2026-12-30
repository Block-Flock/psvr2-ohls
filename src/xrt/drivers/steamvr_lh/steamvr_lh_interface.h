// Copyright 2023, Shawn Wallace
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief SteamVR driver device interface.
 * @author Shawn Wallace <yungwallace@live.com>
 * @ingroup drv_steamvr_lh
 */

#include <xrt/xrt_defines.h>
#include <xrt/xrt_results.h>

#include <stdbool.h>

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @defgroup drv_steamvr_lh Wrapper for the SteamVR Lighthouse driver.
 * @ingroup drv
 *
 * @brief Wrapper driver around the SteamVR Lighthouse driver.
 */

/*!
 * @dir drivers/steamvr_lh
 *
 * @brief @ref drv_steamvr_lh files.
 */

/*!
 * Should lighthouse devices be created next to a headset from another driver?
 *
 * True if STEAMVR_LH_ENABLE is true, or if it is not set and OPENHOUSE_PATH is.
 *
 * @ingroup drv_steamvr_lh
 */
bool
steamvr_lh_is_enabled(void);

/*!
 * Creates the steamvr system devices.
 *
 * Loads OpenHouse's driver if it is installed or OPENHOUSE_PATH is set, Valve's from the SteamVR
 * install otherwise.
 *
 * @ingroup drv_steamvr_lh
 */
enum xrt_result
steamvr_lh_create_devices(struct xrt_prober *xp, struct xrt_system_devices **out_xsysd);


/*!
 * Places the lighthouse tracking space in the space of something else, such as the headset's own tracking. All
 * functions may be called from any thread.
 *
 * @ingroup drv_steamvr_lh
 */
struct steamvr_lh_space_aligner
{
	void *userdata;

	/*!
	 * A base station's pose in the raw lighthouse space, on every update.
	 *
	 * @param channel Channel of a 2.0 base station, 0 for a 1.0 one or if unknown.
	 */
	void (*station_updated)(void *userdata, const char *serial, const struct xrt_pose *pose, uint32_t channel);

	//! The position of a controller or tracker in the raw lighthouse space, whenever it is tracked.
	void (*device_updated)(void *userdata,
	                       uint32_t device,
	                       const struct xrt_vec3 *position,
	                       int64_t timestamp_ns);

	//! Gets the pose of the raw lighthouse space in the other space, false if it is not known.
	bool (*get_alignment)(void *userdata, struct xrt_pose *out_pose);

	//! Called once, when nothing else will be.
	void (*destroy)(void *userdata);
};

/*!
 * Sets the aligner the next call to @ref steamvr_lh_create_devices will use, which then owns it. Until its alignment is
 * known devices are where they are without one, that is placed by SteamVR's room setup.
 *
 * @ingroup drv_steamvr_lh
 */
void
steamvr_lh_set_space_aligner(const struct steamvr_lh_space_aligner *aligner);

#ifdef __cplusplus
}
#endif
