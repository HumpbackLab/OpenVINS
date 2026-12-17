// SPDX-License-Identifier: GPL-3.0-or-later
#include "ive-frontend.h"
#include "ive-lk-wire.h"
#include "worker-io.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

namespace tidesense_ive {
namespace {

const char *helper()
{
    static const char *path = std::getenv("OPENVINS_IVE_HELPER");
    return path;
}

class Worker {
public:
    explicit Worker(int fd) : fd_(fd) {}

    explicit Worker(const char *path)
    {
        int pair[2];
        if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair) != 0)
            throw std::runtime_error("Cannot create IVE socketpair");
        const timeval timeout{5, 0};
        if (setsockopt(pair[0], SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
            setsockopt(pair[0], SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout))) {
            close(pair[0]);
            close(pair[1]);
            throw std::runtime_error("Cannot set IVE socket timeout");
        }
        pid_ = fork();
        if (pid_ == 0) {
            close(pair[0]);
            if (dup2(pair[1], STDIN_FILENO) < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
                _exit(126);
            close(pair[1]);
            execl(path, path, static_cast<char *>(nullptr));
            _exit(127);
        }
        close(pair[1]);
        if (pid_ < 0) {
            close(pair[0]);
            throw std::runtime_error("Cannot start IVE worker");
        }
        fd_ = pair[0];
    }

    ~Worker()
    {
        if (pid_ < 0)
            return; // Borrowed live socket.
        close(fd_);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    }

    void send(void *data, size_t size)
    {
        if (worker_transfer(fd_, data, size, 1) != 1)
            throw std::runtime_error("TideSense IVE LK request failed");
    }

    void receive(void *data, size_t size)
    {
        if (worker_transfer(fd_, data, size, 0) != 1)
            throw std::runtime_error("TideSense IVE LK did not return a result");
    }

    void upload(const std::vector<cv::Mat> &images, const ive_lk_request &request)
    {
        for (unsigned level = 0; level < images.size(); ++level) {
            const cv::Mat &image = images.at(level);
            const unsigned height = request.height >> level;
            const unsigned stride = ive_lk_stride(request.width >> level);
            pixels_.resize(stride * height);
            for (unsigned row = 0; row < height; ++row) {
                const auto *source = image.ptr(std::min(row, static_cast<unsigned>(image.rows - 1)));
                auto *destination = pixels_.data() + row * stride;
                std::memcpy(destination, source, image.cols);
                std::memset(destination + image.cols, source[image.cols - 1], stride - image.cols);
            }
            send(pixels_.data(), pixels_.size());
        }
    }

private:
    int fd_ = -1;
    pid_t pid_ = -1;
    std::vector<unsigned char> pixels_;
};

std::optional<Worker> live_worker;

Worker &connection()
{
    if (live_worker)
        return *live_worker;
    static Worker replay_worker(helper());
    return replay_worker;
}

}

void set_live_socket(int fd) noexcept
{
    if (fd < 0)
        live_worker.reset();
    else
        live_worker.emplace(fd);
}

bool enabled() noexcept
{
    return live_worker.has_value() || helper() != nullptr;
}

static unsigned pyramid_levels(const cv::Mat &image)
{
    return image.cols == 640 && image.rows == 400 ? IVE_LK_MAX_LEVELS : IVE_LK_LEVELS;
}

void pyramid(const cv::Mat &image, std::vector<cv::Mat> &output, cv::Size window, int levels)
{
    if (enabled())
        cv::buildOpticalFlowPyramid(image, output, window, pyramid_levels(image) - 1, false);
    else
        cv::buildOpticalFlowPyramid(image, output, window, levels);
}

void track(const std::vector<cv::Mat> &previous, const std::vector<cv::Mat> &current,
           const std::vector<cv::Point2f> &points, std::vector<cv::Point2f> &next,
           std::vector<unsigned char> &status, std::vector<float> &error,
           cv::Size window, int levels, cv::TermCriteria criteria, int flags,
           const std::vector<unsigned char> &shallow)
{
    if (!enabled()) {
        cv::calcOpticalFlowPyrLK(previous, current, points, next, status, error,
                                 window, levels, criteria, flags);
        return;
    }
    if (points.empty() || points.size() > IVE_LK_POINTS || points.size() != next.size() ||
        previous.empty() || previous.size() != pyramid_levels(previous.front()) || current.size() != previous.size())
        throw std::runtime_error("Unsupported input for TideSense IVE LK");

    const unsigned width = previous[0].cols;
    const unsigned height = previous[0].rows;
    // IVE rejects the native 80x50 top level. upload() replicates the last
    // row to 80x64. Keep all point checks in the original image coordinates.
    const unsigned scale = 1u << (previous.size() - 1);
    const auto padded = [scale](unsigned n) {
        return std::max(64u * scale, (n + scale - 1) & ~(scale - 1));
    };
    ive_lk_request request{padded(width), padded(height), static_cast<uint16_t>(points.size()),
                           static_cast<uint16_t>(previous.size() - IVE_LK_LEVELS)};
    for (unsigned level = 0; level < previous.size(); ++level) {
        const cv::Mat &image = previous[level];
        if (image.empty() || image.type() != CV_8UC1 || current[level].type() != CV_8UC1 ||
            image.size() != current[level].size() || image.cols > static_cast<int>(request.width >> level) ||
            image.rows > static_cast<int>(request.height >> level))
            throw std::runtime_error("Unsupported pyramid layout for TideSense IVE LK");
    }

    Worker &worker = connection();
    std::array<ive_lk_point, IVE_LK_POINTS> previous_points, next_points;
    std::array<uint16_t, IVE_LK_POINTS> errors;
    status.resize(points.size());
    error.resize(points.size());
    if (!shallow.empty() && shallow.size() != points.size())
        throw std::runtime_error("Invalid IVE level selection");
    std::array<size_t, IVE_LK_POINTS> order;
    size_t full = 0;
    for (size_t i = 0; i < points.size(); ++i)
        if (shallow.empty() || !shallow[i])
            order[full++] = i;
    const size_t fine = points.size() - full;
    if (fine) {
        size_t dst = full;
        for (size_t i = 0; i < points.size(); ++i)
            if (shallow[i])
                order[dst++] = i;
        request.extra_levels |= static_cast<uint16_t>(fine << 1);
    }
    for (size_t i = 0; i < points.size(); ++i) {
        const auto index = order[i];
        const auto fixed = [](const cv::Point2f &point) {
            return ive_lk_point{static_cast<int32_t>(std::lround(point.x * IVE_LK_SCALE)),
                                static_cast<int32_t>(std::lround(point.y * IVE_LK_SCALE))};
        };
        previous_points[i] = fixed(points[index]);
        next_points[i] = fixed(next[index]);
    }
    worker.send(&request, sizeof(request));
    worker.upload(previous, request);
    worker.upload(current, request);
    std::array<unsigned char, IVE_LK_POINTS> valid;
    auto batch = [&](size_t offset, size_t count) {
        if (!count)
            return;
        const size_t bytes = count * sizeof(ive_lk_point);
        worker.send(previous_points.data() + offset, bytes);
        worker.send(next_points.data() + offset, bytes);
        worker.receive(next_points.data() + offset, bytes);
        worker.receive(valid.data() + offset, count);
        worker.receive(errors.data() + offset, count * sizeof(uint16_t));
    };
    batch(0, full);
    batch(full, fine);
    for (size_t i = 0; i < points.size(); ++i) {
        const auto index = order[i];
        status[index] = valid[i];
        if (status[index]) {
            next[index].x = next_points[i].x / static_cast<float>(IVE_LK_SCALE);
            next[index].y = next_points[i].y / static_cast<float>(IVE_LK_SCALE);
        }
        status[index] = status[index] && next[index].x >= 0 && next[index].x < width &&
                        next[index].y >= 0 && next[index].y < height;
        error[index] = status[index] ? errors[i] / static_cast<float>(IVE_LK_SCALE) : 0;
    }
}

}
