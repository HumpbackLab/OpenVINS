// SPDX-License-Identifier: GPL-3.0-or-later
// Build with g++ -std=c++17 -I/usr/include/eigen3 tests/gyro-ransac.cpp
#include "../gyro-ransac.h"
#include <cassert>
#include <limits>

struct Point {
    float x, y;
};

int main()
{
    using tidesense_openvins::rotation_ransac;
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(0.1f, Eigen::Vector3f::UnitY()).toRotationMatrix();
    constexpr float gate = 2.f / 400;
    std::vector<Point> before, after;
    std::vector<unsigned char> expected;
    for (int i = 0; i < 60; ++i) {
        const Eigen::Vector3f ray(0.1f * (i % 10 - 5), 0.12f * (i / 10 - 3), 1);
        const Eigen::Vector3f moved = rotation * ray * (2 + i % 5) + Eigen::Vector3f(0.12f, 0, 0);
        const bool outlier = i % 4 == 0;
        before.push_back({ray.x(), ray.y()});
        after.push_back({moved.x() / moved.z(), moved.y() / moved.z() + (outlier ? 0.08f : 0.0002f)});
        expected.push_back(!outlier);
    }
    std::vector<unsigned char> mask;
    assert(rotation_ransac(before, after, rotation, gate, mask));
    assert(mask == expected);

    // Reuse the output buffer. Each fallback must leave it untouched.
    assert(!rotation_ransac(before, before, Eigen::Matrix3f::Identity(), gate, mask));
    assert(!rotation_ransac(before, after, rotation, 0, mask));
    // Many independent planes, but no common translation axis.
    auto incompatible = after;
    for (int i = 0; i < 60; ++i)
        incompatible[i] = {std::sin(1.73f * i), std::cos(2.21f * i)};
    assert(!rotation_ransac(before, incompatible, rotation, gate, mask));
    after[0].x = std::numeric_limits<float>::quiet_NaN();
    assert(!rotation_ransac(before, after, rotation, gate, mask));
    after.resize(11);
    assert(!rotation_ransac(before, after, rotation, gate, mask));
    before.resize(11);
    assert(!rotation_ransac(before, after, rotation, gate, mask));
    assert(mask == expected);
}
