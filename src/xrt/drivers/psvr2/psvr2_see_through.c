// Copyright 2026, Monado contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Control of the PSVR2's own see-through mode.
 *
 * The headset draws the camera picture itself, so this works without a
 * DisplayPort signal. It is separate from the camera frames given to
 * applications.
 *
 * @ingroup drv_psvr2
 */

#include "os/os_time.h"

#include "util/u_debug.h"
#include "util/u_logging.h"
#include "util/u_time.h"

#include "psvr2.h"

#define SEE_THROUGH_ATTEMPTS 3
#define SEE_THROUGH_RETRY_NS (U_TIME_1MS_IN_NS * 50)

DEBUG_GET_ONCE_BOOL_OPTION(psvr2_see_through, "PSVR2_SEE_THROUGH", true)

static bool
send_see_through(struct psvr2_hmd *hmd, bool enable)
{
	// Sony's driver always sends 3 as the second byte, its meaning is unknown.
	uint8_t data[2] = {enable ? 1 : 0, 3};

	for (int i = 0; i < SEE_THROUGH_ATTEMPTS; i++) {
		if (i > 0) {
			os_nanosleep(SEE_THROUGH_RETRY_NS);
		}
		if (send_psvr2_control(hmd, PSVR2_REPORT_ID_SET_SEE_THROUGH, 1, data, sizeof(data))) {
			return true;
		}
	}
	return false;
}

/*
 * Control transfers block, and must not be made from a libusb callback, so
 * they are all made here.
 */
static void *
see_through_thread(void *ptr)
{
	struct psvr2_hmd *hmd = ptr;
	struct psvr2_see_through *st = &hmd->see_through;

	// Only used by this thread. A failed "on" may still have reached the headset.
	bool may_be_on = false;

	os_thread_helper_lock(&st->thread);
	while (os_thread_helper_is_running_locked(&st->thread)) {
		if (st->wanted == st->active) {
			os_thread_helper_wait_locked(&st->thread);
			continue;
		}
		bool enable = st->wanted;
		os_thread_helper_unlock(&st->thread);

		may_be_on = may_be_on || enable;
		// The jump can come before the transfer returns, or a while after it.
		psvr2_expect_slam_jump(hmd, true);
		bool sent = send_see_through(hmd, enable);
		psvr2_expect_slam_jump(hmd, false);
		if (!sent) {
			U_LOG_IFL_E(hmd->log_level, "Could not turn see-through %s", enable ? "on" : "off");
		} else {
			// Not read back, the headset still reports the old state for a while.
			U_LOG_IFL_I(hmd->log_level, "Sent see-through %s", enable ? "on" : "off");
			may_be_on = enable;
		}

		os_thread_helper_lock(&st->thread);
		if (sent) {
			st->active = enable;
		} else if (st->wanted == enable) {
			// Give up until the next button press, instead of retrying forever.
			st->wanted = st->active;
		}
	}
	os_thread_helper_unlock(&st->thread);

	// Don't leave the wearer in see-through once nothing can turn it off.
	if (may_be_on && !send_see_through(hmd, false)) {
		U_LOG_IFL_W(hmd->log_level, "Could not turn see-through off while stopping");
	}
	return NULL;
}

bool
psvr2_see_through_start(struct psvr2_hmd *hmd)
{
	if (!debug_get_bool_option_psvr2_see_through()) {
		return true;
	}

	if (os_thread_helper_init(&hmd->see_through.thread) != 0) {
		return false;
	}
	if (os_thread_helper_start(&hmd->see_through.thread, see_through_thread, hmd) != 0) {
		return false;
	}
	U_LOG_IFL_I(hmd->log_level, "The function button toggles see-through");
	return true;
}

bool
psvr2_see_through_enabled(struct psvr2_hmd *hmd)
{
	return hmd->see_through.thread.initialized;
}

void
psvr2_see_through_stop(struct psvr2_hmd *hmd)
{
	if (psvr2_see_through_enabled(hmd)) {
		os_thread_helper_stop_and_wait(&hmd->see_through.thread);
	}
}

void
psvr2_see_through_destroy(struct psvr2_hmd *hmd)
{
	if (psvr2_see_through_enabled(hmd)) {
		os_thread_helper_destroy(&hmd->see_through.thread);
	}
}

void
psvr2_see_through_toggle(struct psvr2_hmd *hmd)
{
	struct psvr2_see_through *st = &hmd->see_through;

	if (!psvr2_see_through_enabled(hmd)) {
		return;
	}
	os_thread_helper_lock(&st->thread);
	st->wanted = !st->wanted;
	os_thread_helper_signal_locked(&st->thread);
	os_thread_helper_unlock(&st->thread);
}

void
psvr2_see_through_handle_status(struct psvr2_hmd *hmd, bool button, bool worn)
{
	struct psvr2_see_through *st = &hmd->see_through;

	if (!psvr2_see_through_enabled(hmd)) {
		return;
	}

	os_thread_helper_lock(&st->thread);
	// The first report only sets the baseline, so a held button does nothing.
	if (st->have_status) {
		bool wanted = st->wanted;
		if (button && !st->last_button) {
			wanted = !wanted;
		}
		if (!worn && st->last_worn) {
			wanted = false;
		}
		if (wanted != st->wanted) {
			st->wanted = wanted;
			os_thread_helper_signal_locked(&st->thread);
		}
	}
	st->have_status = true;
	st->last_button = button;
	st->last_worn = worn;
	os_thread_helper_unlock(&st->thread);
}
