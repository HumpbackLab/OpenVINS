// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_OPENVINS_LIVE_CAMERA_WIRE_H
#define TIDESENSE_OPENVINS_LIVE_CAMERA_WIRE_H

#include <stdint.h>

enum { LIVE_CAMERA_WIDTH = 640, LIVE_CAMERA_HEIGHT = 400, LIVE_IVE_FD = 3 };

struct live_camera_frame {
    uint64_t timestamp_ns;
    uint64_t sequence;
    uint32_t width;
    uint32_t height;
    uint32_t sensor_sequence;
    uint32_t reserved;
};

#endif
