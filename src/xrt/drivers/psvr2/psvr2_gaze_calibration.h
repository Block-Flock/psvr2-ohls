// Copyright 2026, Monado contributors
// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The Toolkit's packed vendor-data item 3 header has a calibration ID at
 * bytes 12..15 and an enabled-eye byte at 16. Only save both-eye, nonzero-ID
 * records; other field meanings and version semantics remain unverified. */
#define PSVR2_GAZE_CALIBRATION_MIN_SIZE 29u
#define PSVR2_GAZE_CALIBRATION_MAX_SIZE 0x40000u

static inline bool
psvr2_gaze_calibration_is_valid(const uint8_t *data, size_t size)
{
	if (data == NULL || size < PSVR2_GAZE_CALIBRATION_MIN_SIZE || size > PSVR2_GAZE_CALIBRATION_MAX_SIZE) {
		return false;
	}
	return data[16] == 2 && (data[12] | data[13] | data[14] | data[15]) != 0;
}
