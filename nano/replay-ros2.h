// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "ros2-pose-wire.h"

#include <Eigen/Geometry>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace tidesense_openvins {

class ReplayRos2 {
public:
    ReplayRos2()
    {
        const char *enabled = std::getenv("OPENVINS_ROS2");
        if (!enabled || std::strcmp(enabled, "0") == 0)
            return;
        if (std::strcmp(enabled, "1") != 0)
            throw std::runtime_error("OPENVINS_ROS2 must be 0 or 1");
        const char *publisher = std::getenv("OPENVINS_ROS2_PUBLISHER");
        if (!publisher || access(publisher, X_OK))
            throw std::runtime_error("Build and deploy the ROS 2 publisher with build-ros2.sh");

        int pair[2];
        if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair))
            throw std::runtime_error("Cannot create the ROS 2 publisher socket");
        pid_ = fork();
        if (pid_ == 0) {
            close(pair[0]);
            if (dup2(pair[1], STDIN_FILENO) < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
                _exit(126);
            close(pair[1]);
            execl(publisher, publisher, static_cast<char *>(nullptr));
            _exit(127);
        }
        close(pair[1]);
        if (pid_ < 0) {
            close(pair[0]);
            throw std::runtime_error("Cannot start the ROS 2 pose publisher");
        }
        fd_ = pair[0];
    }
    ReplayRos2(const ReplayRos2 &) = delete;
    ReplayRos2 &operator=(const ReplayRos2 &) = delete;

    ~ReplayRos2()
    {
        if (fd_ >= 0)
            close(fd_);
        if (pid_ > 0) {
            // Give DDS time to finish normally, even if discovery failed.
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            do {
                const pid_t result = waitpid(pid_, nullptr, WNOHANG);
                if (result != 0 && (result > 0 || errno != EINTR))
                    return;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            } while (std::chrono::steady_clock::now() < deadline);
            kill(pid_, SIGKILL);
            while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
        }
    }

    template<class Manager>
    void submit(Manager &vio, uint64_t timestamp_ns, double camera_time)
    {
        if (fd_ < 0)
            return;

        Ros2PosePacket packet{};
        packet.timestamp_ns = timestamp_ns;
        const auto state = vio.get_state();
        if (vio.initialized() && std::abs(state->_timestamp - camera_time) < 1e-6) {
            const Eigen::Vector3d p = state->_imu->pos().template cast<double>();
            // OpenVINS stores JPL G-to-I. The pose message is Hamilton I-to-G.
            const Eigen::Quaterniond q = Eigen::Quaterniond(
                state->_imu->Rot().template cast<double>().transpose()).normalized();
            if (p.allFinite() && q.coeffs().allFinite() && q.squaredNorm() > 0.0) {
                packet.tracking = 1;
                std::memcpy(packet.position, p.data(), sizeof(packet.position));
                std::memcpy(packet.orientation, q.coeffs().data(), sizeof(packet.orientation));
            }
        }
        if (send(fd_, &packet, sizeof(packet), MSG_DONTWAIT | MSG_NOSIGNAL) < 0 &&
            errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            std::cerr << "ROS 2 pose publisher disconnected\n";
            close(fd_);
            fd_ = -1;
        }
    }

private:
    int fd_ = -1;
    pid_t pid_ = -1;
};

}
