// Copyright 2025, Beyley Cardellio
// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  PS VR2 prober code.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup xrt_iface
 */

#include "xrt/xrt_config_drivers.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_system.h"

#include "util/u_debug.h"
#include "util/u_misc.h"
#include "util/u_logging.h"
#include "util/u_trace_marker.h"
#include "util/u_builder_search.h"

#include "target_builder_helpers.h"

#include "psvr2/psvr2_interface.h"
#include "psvr2/psvr2_lighthouse_sync.h"

#ifdef XRT_BUILD_DRIVER_SOLARXR
#include "b_system_devices.h"
#include "solarxr/solarxr_interface.h"
#endif

#ifdef XRT_BUILD_DRIVER_PSSENSE
#include "pssense/pssense_interface.h"
#endif

#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
#include "steamvr_lh/steamvr_lh_interface.h"
#include "vive/vive_common.h"

#include <stdlib.h>

#define DOORMAN_VID 0x6767
#define DOORMAN_PID 0x0727
#endif

/*
 *
 * Internal structures
 *
 */

struct psvr2_builder
{
	struct t_builder base;

	enum u_logging_level log_level;
};

static struct psvr2_builder *
psvr2_builder(struct xrt_builder *xb)
{
	return (struct psvr2_builder *)xb;
}

/*
 *
 * Misc stuff.
 *
 */

DEBUG_GET_ONCE_LOG_OPTION(psvr2_log, "PSVR2_LOG", U_LOGGING_WARN)

#define PSVR2_ERROR(p, ...) U_LOG_IFL_E(p->log_level, __VA_ARGS__)
#define PSVR2_INFO(p, ...) U_LOG_IFL_I(p->log_level, __VA_ARGS__)
#define PSVR2_DEBUG(p, ...) U_LOG_IFL_D(p->log_level, __VA_ARGS__)

#ifdef XRT_BUILD_DRIVER_SOLARXR
DEBUG_GET_ONCE_BOOL_OPTION(psvr2_solarxr_enable, "PSVR2_SOLARXR_ENABLE", false)

struct psvr2_solarxr_owner
{
	void (*next_destroy)(struct xrt_system_devices *);
	uint32_t first, count;
};

static void
psvr2_solarxr_shutdown(struct xrt_system_devices *s)
{
	struct b_system_devices *b = b_system_devices(s);
	struct psvr2_solarxr_owner *owner = b->builder_teardown_data;
	b->builder_teardown_data = NULL;
	s->destroy = owner->next_destroy;
	struct xrt_device **batch = &s->static_xdevs[owner->first];
	solarxr_device_clear_feeder_devices(batch[0]);
	if (s->static_roles.body == batch[0]) {
		s->static_roles.body = NULL;
	}
	for (uint32_t n = owner->count; n > 0; --n) {
		xrt_device_destroy(&batch[n - 1]);
	}
	if (s->static_xdev_count == owner->first + owner->count) {
		s->static_xdev_count = owner->first;
	}
	free(owner);
	s->destroy(s);
}

static bool
psvr2_solarxr_append(struct xrt_system_devices *s, struct xrt_device *head)
{
	struct b_system_devices *b = b_system_devices(s);
	const size_t used = s->static_xdev_count;
	const size_t max = ARRAY_SIZE(s->static_xdevs);
	if (head == NULL || head->tracking_origin == NULL || s->destroy == NULL ||
	    b->builder_teardown_data != NULL || s->static_roles.body != NULL ||
	    used >= max || max - used < 2) {
		return false;
	}
	for (size_t i = 0; i < used; ++i) {
		if (s->static_xdevs[i] != NULL && s->static_xdevs[i]->supported.body_tracking) {
			return false;
		}
	}
	struct psvr2_solarxr_owner *owner = calloc(1, sizeof(*owner));
	if (owner == NULL) {
		return false;
	}
	struct xrt_device *batch[XRT_SYSTEM_MAX_DEVICES] = {0};
	const uint32_t n = solarxr_device_create_xdevs(head->tracking_origin, batch, (uint32_t)(max - used));
	if (n < 2 || !solarxr_device_add_feeder_device(batch[0], head)) {
		for (uint32_t i = n; i > 0; --i) {
			xrt_device_destroy(&batch[i - 1]);
		}
		free(owner);
		return false;
	}
	owner->next_destroy = s->destroy;
	owner->first = (uint32_t)used;
	owner->count = n;
	b->builder_teardown_data = owner;
	s->destroy = psvr2_solarxr_shutdown;
	for (uint32_t i = 0; i < n; ++i) {
		s->static_xdevs[s->static_xdev_count++] = batch[i];
	}
	s->static_roles.body = batch[0];
	return true;
}
#endif

static const char *driver_list[] = {
    "psvr2",
    "pssense",
#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
    "steamvr_lh",
#endif
};


/*
 *
 * Member functions.
 *
 */

static xrt_result_t
psvr2_estimate_system(struct xrt_builder *xb,
                      cJSON *config,
                      struct xrt_prober *xp,
                      struct xrt_builder_estimate *estimate)
{
	struct psvr2_builder *pb = psvr2_builder(xb);

	struct xrt_prober_device **xpdevs = NULL;
	size_t xpdev_count = 0;
	xrt_result_t xret = XRT_SUCCESS;

	U_ZERO(estimate);

	xret = xrt_prober_lock_list(xp, &xpdevs, &xpdev_count);
	if (xret != XRT_SUCCESS) {
		return xret;
	}

	struct xrt_prober_device *dev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSVR2_VID, PSVR2_PID, XRT_BUS_TYPE_USB);
	if (dev != NULL) {
		estimate->certain.head = true;
		estimate->certain.dof6 = true;
	}

#ifdef XRT_BUILD_DRIVER_PSSENSE
	struct xrt_prober_device *dev_controller_left =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_LEFT, XRT_BUS_TYPE_BLUETOOTH);
	if (dev_controller_left != NULL) {
		estimate->certain.left = true;
	}

	struct xrt_prober_device *dev_controller_right =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_RIGHT, XRT_BUS_TYPE_BLUETOOTH);
	if (dev_controller_right != NULL) {
		estimate->certain.right = true;
	}
#endif

	PSVR2_DEBUG(pb, "PSVR2 builder estimate: head %d, left %d, right %d", estimate->certain.head,
	            estimate->certain.left, estimate->certain.right);

	xret = xrt_prober_unlock_list(xp, &xpdevs);
	assert(xret == XRT_SUCCESS);

	return XRT_SUCCESS;
}

#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
/*!
 * Is anything plugged in that lighthouse devices can come through? That is Valve's and HTC's dongles, controllers and
 * trackers, and Doorman, the dongle of OpenHouse. Waiting for controllers takes a while, so it isn't done for nothing.
 */
static bool
has_lighthouse_usb(struct xrt_prober_device **xpdevs, size_t xpdev_count)
{
	// OpenHouse plays a recording, there is no hardware.
	if (getenv("LH_REPLAY") != NULL) {
		return true;
	}

	for (size_t i = 0; i < xpdev_count; i++) {
		const struct xrt_prober_device *dev = xpdevs[i];
		if (dev == NULL || dev->bus != XRT_BUS_TYPE_USB) {
			continue;
		}
		if (dev->vendor_id == VALVE_VID || dev->vendor_id == HTC_VID ||
		    (dev->vendor_id == DOORMAN_VID && dev->product_id == DOORMAN_PID)) {
			return true;
		}
	}

	return false;
}

static void
aligner_station_updated(void *userdata, const char *serial, const struct xrt_pose *pose, uint32_t channel)
{
	psvr2_lighthouse_sync_set_station((struct psvr2_lighthouse_sync *)userdata, serial, pose, channel);
}

static void
aligner_device_updated(void *userdata, uint32_t device, const struct xrt_vec3 *position, int64_t timestamp_ns)
{
	psvr2_lighthouse_sync_push_device((struct psvr2_lighthouse_sync *)userdata, device, position, timestamp_ns);
}

static bool
aligner_get_alignment(void *userdata, struct xrt_pose *out_pose)
{
	return psvr2_lighthouse_sync_get_alignment((struct psvr2_lighthouse_sync *)userdata, out_pose);
}

static void
aligner_destroy(void *userdata)
{
	struct psvr2_lighthouse_sync *ls = (struct psvr2_lighthouse_sync *)userdata;
	psvr2_lighthouse_sync_reference(&ls, NULL);
}

/*!
 * Have the headset's cameras keep the lighthouse devices in the headset's space, if that is enabled.
 */
static void
align_lighthouse_to_head(struct xrt_device *head_xdev)
{
	struct psvr2_lighthouse_sync *ls = NULL;
	if (head_xdev != NULL) {
		// Lighthouse devices are destroyed after the head, so they need their own reference.
		psvr2_lighthouse_sync_reference(&ls, psvr2_hmd_get_lighthouse_sync(head_xdev));
	}
	if (ls == NULL) {
		return;
	}

	struct steamvr_lh_space_aligner aligner = {
	    .userdata = ls,
	    .station_updated = aligner_station_updated,
	    .device_updated = aligner_device_updated,
	    .get_alignment = aligner_get_alignment,
	    .destroy = aligner_destroy,
	};
	steamvr_lh_set_space_aligner(&aligner);
}
#endif

static xrt_result_t
psvr2_open_system_impl(struct xrt_builder *xb,
                       cJSON *config,
                       struct xrt_prober *xp,
                       struct xrt_tracking_origin *origin,
                       struct xrt_system_devices *xsysd,
                       struct xrt_frame_context *xfctx,
                       struct t_builder_roles_helper *tbrh)
{
	struct psvr2_builder *pb = psvr2_builder(xb);

	struct xrt_prober_device **xpdevs = NULL;
	size_t xpdev_count = 0;
	xrt_result_t xret = XRT_SUCCESS;

	DRV_TRACE_MARKER();

	xret = xrt_prober_lock_list(xp, &xpdevs, &xpdev_count);
	if (xret != XRT_SUCCESS) {
		goto unlock_and_fail;
	}

#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
	const bool use_lighthouse = steamvr_lh_is_enabled() && has_lighthouse_usb(xpdevs, xpdev_count);
	if (steamvr_lh_is_enabled() && !use_lighthouse) {
		PSVR2_INFO(pb, "No lighthouse dongle or controller is plugged in, starting without them");
		// Nothing to line up with the headset, so leave its cameras as they are. Read when the headset is made.
		setenv("PSVR2_LIGHTHOUSE_SYNC", "0", 1);
	}
#endif

	struct xrt_device *head_xdev = NULL;
	struct xrt_prober_device *head_xpdev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSVR2_VID, PSVR2_PID, XRT_BUS_TYPE_USB);
	if (head_xpdev != NULL) {
		head_xdev = psvr2_hmd_create(head_xpdev);
		if (head_xdev == NULL) {
			PSVR2_ERROR(pb, "PSVR2 HMD device creation failed");
			goto unlock_and_fail;
		}

		xsysd->static_xdevs[xsysd->static_xdev_count++] = head_xdev;
	}

	tbrh->head = head_xdev;
	tbrh->eyes = head_xdev;
	tbrh->face = head_xdev;

#ifdef XRT_BUILD_DRIVER_PSSENSE
	struct xrt_device *left_xdev = NULL;
	struct xrt_prober_device *left_xpdev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_LEFT, XRT_BUS_TYPE_BLUETOOTH);
	if (left_xpdev != NULL) {
		left_xdev = pssense_create(xp, left_xpdev, xfctx, NULL);
		if (left_xdev == NULL) {
			PSVR2_ERROR(pb, "PS Sense left controller device creation failed");
		} else {
			xsysd->static_xdevs[xsysd->static_xdev_count++] = left_xdev;
		}
	}

	struct xrt_device *right_xdev = NULL;
	struct xrt_prober_device *right_xpdev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_RIGHT, XRT_BUS_TYPE_BLUETOOTH);
	if (right_xpdev != NULL) {
		right_xdev = pssense_create(xp, right_xpdev, xfctx, NULL);
		if (right_xdev == NULL) {
			PSVR2_ERROR(pb, "PS Sense right controller device creation failed");
		} else {
			xsysd->static_xdevs[xsysd->static_xdev_count++] = right_xdev;
		}
	}

	tbrh->left = left_xdev;
	tbrh->right = right_xdev;
#endif

#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
	if (use_lighthouse) {
		PSVR2_DEBUG(pb, "Lighthouse tracking enabled, attempting to create lighthouse devices");
		struct xrt_system_devices *lighthouse_xsysd = NULL;
		align_lighthouse_to_head(head_xdev);
		xrt_result_t lighthouse_result = steamvr_lh_create_devices(xp, &lighthouse_xsysd);

		if (lighthouse_result == XRT_SUCCESS && lighthouse_xsysd != NULL) {
			PSVR2_DEBUG(pb, "Found %zu lighthouse devices", lighthouse_xsysd->static_xdev_count);
			// Controllers made for one hand go first, so that one for either hand can't take their place.
			for (uint32_t i = 0; i < lighthouse_xsysd->static_xdev_count &&
			                     xsysd->static_xdev_count < XRT_SYSTEM_MAX_DEVICES;
			     i++) {
				if (lighthouse_xsysd->static_xdevs[i] != NULL) {
					if (lighthouse_xsysd->static_xdevs[i]->device_type ==
					        XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER &&
					    tbrh->left == NULL) {
						tbrh->left = lighthouse_xsysd->static_xdevs[i];
						tbrh->hand_tracking.conforming.left = lighthouse_xsysd->static_xdevs[i];
					} else if (lighthouse_xsysd->static_xdevs[i]->device_type ==
					               XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER &&
					           tbrh->right == NULL) {
						tbrh->right = lighthouse_xsysd->static_xdevs[i];
						tbrh->hand_tracking.conforming.right =
						    lighthouse_xsysd->static_xdevs[i];
					}
				}
			}

			for (uint32_t i = 0; i < lighthouse_xsysd->static_xdev_count &&
			                     xsysd->static_xdev_count < XRT_SYSTEM_MAX_DEVICES;
			     i++) {
				if (lighthouse_xsysd->static_xdevs[i]->device_type ==
				        XRT_DEVICE_TYPE_ANY_HAND_CONTROLLER &&
				    tbrh->left == NULL) {
					tbrh->left = lighthouse_xsysd->static_xdevs[i];
					tbrh->hand_tracking.conforming.left = lighthouse_xsysd->static_xdevs[i];
				} else if (lighthouse_xsysd->static_xdevs[i]->device_type ==
				               XRT_DEVICE_TYPE_ANY_HAND_CONTROLLER &&
				           tbrh->right == NULL) {
					tbrh->right = lighthouse_xsysd->static_xdevs[i];
					tbrh->hand_tracking.conforming.right = lighthouse_xsysd->static_xdevs[i];
				}
			}

			for (uint32_t i = 0; i < lighthouse_xsysd->static_xdev_count &&
			                     xsysd->static_xdev_count < XRT_SYSTEM_MAX_DEVICES;
			     i++) {
				xsysd->static_xdevs[xsysd->static_xdev_count] = lighthouse_xsysd->static_xdevs[i];
				lighthouse_xsysd->static_xdevs[i] = NULL;
				xsysd->static_xdev_count++;
			}

			// The devices we took now keep the driver alive, and shut it down when the last one goes.
			xrt_system_devices_destroy(&lighthouse_xsysd);
		} else {
			PSVR2_DEBUG(pb, "Failed to create lighthouse devices (result=%d)", lighthouse_result);
		}
	} else {
		PSVR2_DEBUG(pb, "Not using lighthouse devices");
	}
#endif

	xret = xrt_prober_unlock_list(xp, &xpdevs);
	if (xret != XRT_SUCCESS) {
		goto fail;
	}

#ifdef XRT_BUILD_DRIVER_SOLARXR
	if (debug_get_bool_option_psvr2_solarxr_enable() && !psvr2_solarxr_append(xsysd, tbrh->head)) {
		PSVR2_ERROR(pb, "No body tracking from SlimeVR. To use it, start SlimeVR first and then restart this driver");
	}
#endif
	return XRT_SUCCESS;


unlock_and_fail:
	xret = xrt_prober_unlock_list(xp, &xpdevs);
	if (xret != XRT_SUCCESS) {
		return xret;
	}

	/* Fallthrough */
fail:
	return XRT_ERROR_DEVICE_CREATION_FAILED;
}

static void
psvr2_destroy(struct xrt_builder *xb)
{
	free(xb);
}


/*
 *
 * 'Exported' functions.
 *
 */

struct xrt_builder *
t_builder_psvr2_create(void)
{
	struct psvr2_builder *pb = U_TYPED_CALLOC(struct psvr2_builder);

	pb->log_level = debug_get_log_option_psvr2_log();

	// xrt_builder fields.
	pb->base.base.estimate_system = psvr2_estimate_system;
	pb->base.base.open_system = t_builder_open_system_static_roles;
	pb->base.base.destroy = psvr2_destroy;
	pb->base.base.identifier = "psvr2";
	pb->base.base.name = "PlayStation VR 2";
	pb->base.base.driver_identifiers = driver_list;
	pb->base.base.driver_identifier_count = ARRAY_SIZE(driver_list);

	// t_builder fields.
	pb->base.open_system_static_roles = psvr2_open_system_impl;

	return &pb->base.base;
}
