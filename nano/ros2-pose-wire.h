// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

// Local ARMv7 socket only. ROS 2 serialization is owned by the publisher.
struct Ros2PosePacket {
    uint64_t timestamp_ns;
    uint64_t tracking;
    double position[3];
    double orientation[4]; // Hamilton xyzw, IMU to odom
};
static_assert(sizeof(Ros2PosePacket) == 72);
