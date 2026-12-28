// SPDX-License-Identifier: BSL-1.0
#include "../src/xrt/drivers/psvr2/psvr2_gaze_shared.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    struct psvr2_gaze_shared_header h = {0};
    assert(sizeof(h) == 64u);
    assert(offsetof(struct psvr2_gaze_shared_header, version) == 8u);
    assert(offsetof(struct psvr2_gaze_shared_header, sequence) == 32u);
    assert(offsetof(struct psvr2_gaze_shared_header, timestamp_ns) == 40u);
    assert(PSVR2_GAZE_IMAGE_WIDTH * PSVR2_GAZE_IMAGE_HEIGHT +
               PSVR2_GAZE_IMAGE_HEADER_SIZE == PSVR2_GAZE_IMAGE_XFER_SIZE);
    memcpy(h.magic, "PSVR2GZ0", 8);
    h.version = 1;
    h.header_size = (uint32_t)sizeof(h);
    h.frame_size = PSVR2_GAZE_IMAGE_XFER_SIZE;
    h.pixels_offset = PSVR2_GAZE_IMAGE_HEADER_SIZE;
    assert(memcmp(h.magic, "PSVR2GZ0", 8) == 0);
    assert(h.header_size == 64);
    assert(h.frame_size - h.pixels_offset == 80000);
    puts("PS VR2 native gaze stream portable ABI: OK");
    return 0;
}
