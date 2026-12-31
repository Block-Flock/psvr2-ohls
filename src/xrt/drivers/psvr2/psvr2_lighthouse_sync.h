// Copyright 2026, Block-Flock and contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps the lighthouse tracking space aligned to the PS VR2 headset's own.
 *
 * The headset finds bright spots in its four tracking cameras itself and streams them (the LED detector). The flashes
 * of a lighthouse base station are such spots. This turns that stream into sightings for the QuestLHSync solver, which
 * finds the yaw and translation from the lighthouse space to the headset's, and keeps following it.
 *
 * Nothing in here talks to USB or to a lighthouse driver, so all of it can be driven by a test. All functions can be
 * called from any thread, and none of them wait for the solver.
 *
 * @ingroup drv_psvr2
 */

#pragma once

#include "xrt/xrt_defines.h"

#include "util/u_logging.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct psvr2_lighthouse_sync;

struct psvr2_lighthouse_sync_params
{
	enum u_logging_level log_level;

	//! Existing directory to keep the alignment in between runs.
	const char *state_dir;

	//! Name of openhouse's shared memory, NULL for the current user's.
	const char *openhouse_room_name;

	//! Existing directory to write everything that is pushed to a new file in, to find out later why it didn't
	//! align. NULL not to.
	const char *record_dir;

	//! Stop recording once the file has this size, 0 to never.
	uint64_t record_max_bytes;

	//! Exposure of the LED detector if it was set, else 0. Decides how long a flash is seen for.
	double exposure_us;

	//! Set if what the head poses are in doesn't drift, as when something else already makes up for that.
	bool steady_space;

	//! Every now and then work out what makes the sightings not fit, and log it. Slow, for replaying recordings.
	bool diagnose;

	//! Don't start a thread, @ref psvr2_lighthouse_sync_process does the work instead. For tests.
	bool manual;
};

/*!
 * Creates an object with one reference.
 */
struct psvr2_lighthouse_sync *
psvr2_lighthouse_sync_create(const struct psvr2_lighthouse_sync_params *params);

/*!
 * Makes @p dst point to @p src, and frees what it pointed to if that was the last reference.
 */
void
psvr2_lighthouse_sync_reference(struct psvr2_lighthouse_sync **dst, struct psvr2_lighthouse_sync *src);

/*!
 * Hands over the headset's calibration block (VD entry 0x11), only the first valid one is used.
 *
 * @return false if it is not laid out as expected.
 */
bool
psvr2_lighthouse_sync_set_calibration(struct psvr2_lighthouse_sync *ls, const uint8_t *data, size_t size);

/*!
 * Sets the host time minus the headset's VTS time.
 */
void
psvr2_lighthouse_sync_push_clock(struct psvr2_lighthouse_sync *ls, int64_t host_minus_vts_ns);

/*!
 * Adds a head pose, as reported by the driver, at a VTS time.
 */
void
psvr2_lighthouse_sync_push_head_pose(struct psvr2_lighthouse_sync *ls, const struct xrt_pose *pose, int64_t vts_ns);

/*!
 * Handles one LED detector payload. The last IMU timestamp, raw and unwrapped, unwraps the payload's.
 */
void
psvr2_lighthouse_sync_push_ld(struct psvr2_lighthouse_sync *ls,
                              const uint8_t *data,
                              size_t size,
                              uint32_t last_imu_vts_us,
                              int64_t last_imu_vts_ns);

/* P0: host CLOCK_MONOTONIC seconds; device VTS is always a separate domain.
 * Legacy callers need not supply callback entry. No extra USB transactions. */
enum psvr2_lh_drop {
	PSVR2_LH_SL_BAD_SIZE, PSVR2_LH_SL_BAD_MAGIC, PSVR2_LH_SL_EMPTY,
	PSVR2_LH_LD_BAD_SIZE, PSVR2_LH_LD_BAD_MAGIC, PSVR2_LH_LD_EMPTY,
	PSVR2_LH_LD_NO_IMU, PSVR2_LH_SL_BAD_POSE, PSVR2_LH_LD_Q_FULL, PSVR2_LH_N_DROP
};
double psvr2_lighthouse_sync_callback_stamp(const struct psvr2_lighthouse_sync *ls);
void psvr2_lighthouse_sync_drop(struct psvr2_lighthouse_sync *ls, enum psvr2_lh_drop reason);
void psvr2_lighthouse_sync_push_head_pose_at(struct psvr2_lighthouse_sync *ls,
    const struct xrt_pose *pose, int64_t vts_ns, double callback_s);
void psvr2_lighthouse_sync_push_ld_at(struct psvr2_lighthouse_sync *ls, const uint8_t *data,
    size_t size, uint32_t last_imu_vts_us, int64_t last_imu_vts_ns, double callback_s);

/*!
 * Sets the pose of a base station in the raw lighthouse space.
 *
 * @param channel Channel of a 2.0 base station, 0 for a 1.0 one or if unknown.
 */
void
psvr2_lighthouse_sync_set_station(struct psvr2_lighthouse_sync *ls,
                                  const char *serial,
                                  const struct xrt_pose *pose,
                                  uint32_t channel);

/*!
 * Sets the letter that a 1.0 base station shows, 'A', 'b' or 'c'. Of a pair, b flashes first. Not needed, but
 * two stations can otherwise only be told apart by where the controllers are.
 */
void
psvr2_lighthouse_sync_set_station_letter(struct psvr2_lighthouse_sync *ls, const char *serial, char letter);

/*!
 * Drops the alignment and what is kept about the headset, and looks for it from scratch.
 */
void
psvr2_lighthouse_sync_start_over(struct psvr2_lighthouse_sync *ls);

/*!
 * Adds the position of a controller or tracker in the raw lighthouse space, at a host time. Ones that are worn or held
 * tell the solver which of two mirrored alignments is right.
 */
void
psvr2_lighthouse_sync_push_device(struct psvr2_lighthouse_sync *ls,
                                  uint32_t device,
                                  const struct xrt_vec3 *position,
                                  int64_t host_ns);

/*! Completed RP header; non-owning, CLOCK_MONOTONIC. Zero length is ignored; NULL with positive length reports invalid bounds. */
void
psvr2_lighthouse_sync_push_rp(struct psvr2_lighthouse_sync *ls, const uint8_t *bytes, size_t length, int64_t host_ns);

/*!
 * Gets the pose of the raw lighthouse space in the headset's space.
 *
 * @return false if it is not known yet.
 */
bool
psvr2_lighthouse_sync_get_alignment(struct psvr2_lighthouse_sync *ls, struct xrt_pose *out_pose);

/*!
 * Handles everything pushed so far. Only for objects created with @ref psvr2_lighthouse_sync_params::manual.
 */
void
psvr2_lighthouse_sync_process(struct psvr2_lighthouse_sync *ls);

#ifdef __cplusplus
}
#endif
