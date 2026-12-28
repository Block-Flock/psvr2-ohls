// Copyright 2026, Monado contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps the PSVR2 head pose continuous when the headset moves its own tracking origin.
 * @ingroup drv_psvr2
 */
#pragma once

#include "xrt/xrt_defines.h"

#include "math/m_vec3.h"

#include <math.h>
#include <stdbool.h>

//! With a longer gap between poses, any difference is taken to be the origin moving.
#define PSVR2_SLAM_MAX_GAP_S 0.1f
//! A head doesn't move faster than this between two poses, on top of the fixed distance.
#define PSVR2_SLAM_MAX_SPEED_M_S 3.0f
#define PSVR2_SLAM_MAX_STEP_M 0.05f
//! Largest believable difference between the gyro and the headset's heading.
#define PSVR2_SLAM_MAX_YAW_STEP_RAD 0.087f

/*!
 * Moves poses from the headset's current origin to the one we started with.
 * Only turns about the vertical axis, both origins are level.
 */
struct psvr2_slam_align
{
	float yaw;
	struct xrt_vec3 offset;
};

static inline struct xrt_quat
psvr2_slam_quat_mul(struct xrt_quat a, struct xrt_quat b)
{
	struct xrt_quat r;
	r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
	r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
	r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
	r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
	return r;
}

static inline struct xrt_vec3
psvr2_slam_yaw_rotate(float yaw, struct xrt_vec3 v)
{
	const float c = cosf(yaw);
	const float s = sinf(yaw);
	struct xrt_vec3 r;
	r.x = c * v.x + s * v.z;
	r.y = v.y;
	r.z = -s * v.x + c * v.z;
	return r;
}

static inline struct xrt_pose
psvr2_slam_align_apply(const struct psvr2_slam_align *align, const struct xrt_pose *raw)
{
	struct xrt_quat turn = {0.0f, sinf(align->yaw * 0.5f), 0.0f, cosf(align->yaw * 0.5f)};
	struct xrt_pose out;
	out.orientation = psvr2_slam_quat_mul(turn, raw->orientation);
	out.position = m_vec3_add(psvr2_slam_yaw_rotate(align->yaw, raw->position), align->offset);
	return out;
}

/*!
 * Changes @p align if @p raw can't be the same head @p dt_s seconds after the
 * last pose, so that it ends up at @p predicted instead.
 *
 * @param out_moved_m   How far the pose was from the prediction.
 * @param out_turned_rad How far its heading was from the prediction.
 * @return Whether @p align was changed.
 */
static inline bool
psvr2_slam_align_update(struct psvr2_slam_align *align,
                        const struct xrt_pose *predicted,
                        const struct xrt_pose *raw,
                        float dt_s,
                        float *out_moved_m,
                        float *out_turned_rad)
{
	const struct xrt_pose now = psvr2_slam_align_apply(align, raw);
	const struct xrt_quat inverse = {-now.orientation.x, -now.orientation.y, -now.orientation.z, now.orientation.w};
	const struct xrt_quat diff = psvr2_slam_quat_mul(predicted->orientation, inverse);

	float turned = 2.0f * atan2f(diff.y, diff.w);
	if (turned > (float)M_PI) {
		turned -= 2.0f * (float)M_PI;
	} else if (turned < -(float)M_PI) {
		turned += 2.0f * (float)M_PI;
	}
	const float moved = m_vec3_len(m_vec3_sub(predicted->position, now.position));
	*out_moved_m = moved;
	*out_turned_rad = turned;

	// Negated so that a pose which isn't a number never changes the alignment.
	if (!(moved < 1000.0f) || !isfinite(turned)) {
		return false;
	}
	if (dt_s <= PSVR2_SLAM_MAX_GAP_S && moved <= PSVR2_SLAM_MAX_STEP_M + PSVR2_SLAM_MAX_SPEED_M_S * dt_s &&
	    fabsf(turned) <= PSVR2_SLAM_MAX_YAW_STEP_RAD) {
		return false;
	}

	align->yaw = remainderf(align->yaw + turned, 2.0f * (float)M_PI);
	align->offset = m_vec3_sub(predicted->position, psvr2_slam_yaw_rotate(align->yaw, raw->position));
	return true;
}
