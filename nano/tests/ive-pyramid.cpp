// SPDX-License-Identifier: GPL-3.0-or-later
#include "../ive-frontend.h"
#include "../ive-lk-wire.h"
#include "../worker-io.h"

#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <unistd.h>

static void check(int width, int height, unsigned levels, unsigned padded_height)
{
    int fd[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fd))
        std::abort();
    tidesense_ive::set_live_socket(fd[0]);
    assert(tidesense_ive::enabled());
    cv::Mat image(height, width, CV_8U);
    cv::randu(image, 0, 256);
    std::vector<cv::Mat> pyramid;
    tidesense_ive::pyramid(image, pyramid, {15, 15}, 5);
    assert(pyramid.size() == levels);

    std::thread worker([&] {
        auto transfer = [&](void *ptr, size_t bytes, bool sending = false) {
            if (worker_transfer(fd[1], ptr, bytes, sending) != 1)
                std::abort();
        };
        ive_lk_request request;
        transfer(&request, sizeof(request));
        assert(ive_lk_levels(&request) == levels && request.count == 2);
        assert(request.width == unsigned(width) && request.height == padded_height);
        for (int frame = 0; frame < 2; ++frame) {
            for (unsigned i = 0; i < levels; ++i) {
                const auto &src = pyramid[i];
                const auto stride = ive_lk_stride(request.width >> i);
                std::vector<unsigned char> data(stride * (request.height >> i));
                transfer(data.data(), data.size());
                for (unsigned y = 0; y < (request.height >> i); ++y) {
                    auto row = src.ptr(std::min(int(y), src.rows - 1));
                    assert(std::memcmp(data.data() + y * stride, row, src.cols) == 0);
                }
            }
        }
        ive_lk_point pts[2];
        transfer(pts, sizeof(pts));
        transfer(pts, sizeof(pts));
        pts[0].y = (height - 1) * IVE_LK_SCALE;
        pts[1].y = height * IVE_LK_SCALE;
        unsigned char status[] = {1, 1};
        uint16_t errors[] = {0, 0};
        transfer(pts, sizeof(pts), true);
        transfer(status, sizeof(status), true);
        transfer(errors, sizeof(errors), true);
    });
    std::vector<cv::Point2f> points{{20, 20}, {50, 50}}, next = points;
    std::vector<unsigned char> status;
    std::vector<float> error;
    tidesense_ive::track(pyramid, pyramid, points, next, status, error, {15, 15}, 5, {}, 0);
    assert(status[0] && !status[1]);
    worker.join();
    tidesense_ive::set_live_socket(-1);
    assert(!tidesense_ive::enabled());
    close(fd[0]);
    close(fd[1]);
}

int main()
{
    unsetenv("OPENVINS_IVE_HELPER");
    check(640, 400, 4, 512);
    check(640, 480, 3, 480);
    check(320, 200, 3, 256);
}
