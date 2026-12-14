// SPDX-License-Identifier: GPL-3.0-or-later
#include "ros2-pose-wire.h"
#include "ros_bridge.hpp"

#include <cerrno>
#include <exception>
#include <iostream>
#include <sys/socket.h>
#include <unistd.h>

int main() try
{
    RosBridge bridge;
    for (;;) {
        Ros2PosePacket packet;
        const auto received = recv(STDIN_FILENO, &packet, sizeof(packet), MSG_TRUNC);
        if (received == 0)
            return 0;
        if (received < 0 && errno == EINTR)
            continue;
        if (received != static_cast<ssize_t>(sizeof(packet))) {
            std::cerr << "Invalid OpenVINS ROS 2 pose packet\n";
            return 1;
        }
        bridge.submit(packet.timestamp_ns, packet.tracking != 0, packet.position, packet.orientation);
    }
} catch (const std::exception &error) {
    std::cerr << "OpenVINS ROS 2 publisher: " << error.what() << '\n';
    return 1;
}
