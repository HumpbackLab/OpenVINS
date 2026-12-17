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

static void check(int width, int height, unsigned levels, unsigned padded_height, std::vector<unsigned char> shallow = {})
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
        assert(ive_lk_shallow(&request) == std::count(shallow.begin(), shallow.end(), 1));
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
        for (unsigned group = 0; group < 2; ++group) {
            const unsigned count = group ? ive_lk_shallow(&request) : 2 - ive_lk_shallow(&request);
            if (!count)
                continue;
            ive_lk_point pts[2];
            transfer(pts, count * sizeof(*pts));
            transfer(pts, count * sizeof(*pts));
            unsigned char valid[] = {1, 1};
            uint16_t errors[2];
            for (unsigned i = 0; i < count; ++i) {
                const bool first = pts[i].x == 20 * IVE_LK_SCALE;
                if (!shallow.empty())
                    assert(shallow[first ? 0 : 1] == group);
                pts[i].y = (height - int(first)) * IVE_LK_SCALE;
                errors[i] = (first ? 3 : 7) * IVE_LK_SCALE;
            }
            transfer(pts, count * sizeof(*pts), true);
            transfer(valid, count, true);
            transfer(errors, count * sizeof(*errors), true);
        }
    });
    std::vector<cv::Point2f> points{{20, 20}, {50, 50}}, next = points;
    std::vector<unsigned char> status;
    std::vector<float> error;
    tidesense_ive::track(pyramid, pyramid, points, next, status, error, {15, 15}, 5, {}, 0, shallow);
    assert(status[0] && !status[1]);
    assert(next[0].y == height - 1 && error[0] == 3 && error[1] == 0);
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
    check(640, 400, 4, 512, {1, 0});
    check(640, 400, 4, 512, {1, 1});
    check(640, 480, 3, 480);
    check(320, 200, 3, 256);
}
