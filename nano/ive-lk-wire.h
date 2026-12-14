// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_IVE_LK_WIRE_H
#define TIDESENSE_IVE_LK_WIRE_H

#include <stdint.h>

/* Local socketpair protocol between the ARM hard-float replay and musl IVE worker. */
enum { IVE_LK_LEVELS = 3, IVE_LK_MAX_LEVELS = 4, IVE_LK_POINTS = 256, IVE_LK_SCALE = 128 };

struct ive_lk_request {
    uint32_t width;
    uint32_t height;
    uint16_t count;
    /* Old three-level requests have zero in the high half of count. */
    uint16_t extra_levels;
};

struct ive_lk_point {
    int32_t x;
    int32_t y;
};

static inline unsigned ive_lk_levels(const struct ive_lk_request *request)
{
    return IVE_LK_LEVELS + request->extra_levels;
}

static inline uint32_t ive_lk_stride(uint32_t width)
{
    return (width + 15u) & ~15u;
}

#endif
