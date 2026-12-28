// SPDX-License-Identifier: BSL-1.0
#pragma once
// Architecture-neutral protocol shared by Monado and Baballonia consumers.
// All values are little-endian. Writers must set sequence odd before copying
// and even after copying. Readers retry if the sequence changes.
#include <stdint.h>
#include <stddef.h>

#define PSVR2_GAZE_IMAGE_XFER_SIZE 80256u
#define PSVR2_GAZE_IMAGE_HEADER_SIZE 256u
#define PSVR2_GAZE_IMAGE_WIDTH 400u
#define PSVR2_GAZE_IMAGE_HEIGHT 200u

#if defined(_MSC_VER)
#pragma pack(push, 1)
#define PSVR2_PACKED
#else
#define PSVR2_PACKED __attribute__((packed))
#endif
struct PSVR2_PACKED psvr2_gaze_shared_header
{
    uint8_t magic[8];         // "PSVR2GZ0"
    uint32_t version;         // 1
    uint32_t header_size;     // 64
    uint32_t width;           // 400
    uint32_t height;          // 200
    uint32_t frame_size;      // 80256, including the VI metadata
    uint32_t pixels_offset;   // 256 from start of raw payload
    uint64_t sequence;        // odd while writing; even once published
    uint64_t timestamp_ns;    // CLOCK_MONOTONIC on Linux
    uint8_t reserved[16];
};
#if defined(_MSC_VER)
#pragma pack(pop)
#endif
#undef PSVR2_PACKED

#if defined(__cplusplus)
static_assert(sizeof(struct psvr2_gaze_shared_header) == 64, "gaze ABI size");
#else
_Static_assert(sizeof(struct psvr2_gaze_shared_header) == 64, "gaze ABI size");
#endif
