// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace tidesense_openvins {

// Unit bearings in the second camera frame. With rotation known, translation
// lies in the plane of each pair. Two independent planes determine its axis.
struct BearingPair {
    Eigen::Vector3f first, second, normal;

    float error(const Eigen::Vector3f &axis) const
    {
        // Larger of the two squared sines of the point-to-epipolar-plane
        // angles. A ray along the translation axis gives no reliable plane.
        const float a = axis.dot(first), b = axis.dot(second);
        const float length2 = 1 - std::max(a * a, b * b);
        const float residual = axis.dot(normal);
        return length2 > 1e-6f ? residual * residual / length2 : 1.f;
    }
};

// Input points are undistorted, in normalized image coordinates. On failure
// leave the output untouched so the caller can use fundamental-matrix RANSAC.
template<class Points>
bool rotation_ransac(const Points &before, const Points &after, const Eigen::Matrix3f &rotation,
                     float gate, std::vector<unsigned char> &mask)
{
    const size_t n = before.size();
    if (n < 12 || after.size() != n || !(gate > 0 && gate < 1))
        return false;

    std::vector<BearingPair> pairs(n);
    for (size_t i = 0; i < n; ++i) {
        auto &p = pairs[i];
        p.first = rotation * Eigen::Vector3f(before[i].x, before[i].y, 1).normalized();
        p.second = Eigen::Vector3f(after[i].x, after[i].y, 1).normalized();
        p.normal = p.first.cross(p.second);
        if (!p.normal.allFinite())
            return false;
    }

    // Fixed sampling makes replay independent of other users of OpenCV's RNG.
    uint32_t state = 1234;
    auto sample = [&]() {
        state = state * 1664525u + 1013904223u;
        return (uint64_t(state) * n) >> 32;
    };
    const float threshold = gate * gate;
    float best = 0;
    Eigen::Vector3f axis = Eigen::Vector3f::Zero();
    for (int j = 0; j < 48; ++j) {
        const auto &a = pairs[sample()].normal;
        const auto &b = pairs[sample()].normal;
        Eigen::Vector3f t = a.cross(b);
        if (t.squaredNorm() < 1e-12f)
            continue;
        t.normalize();
        float score = 0;
        for (const auto &p : pairs)
            score += std::max(0.f, threshold - p.error(t));
        if (score > best) {
            axis = t;
            best = score;
        }
    }
    // Truncated residual score in units of perfect matches.
    if (best < threshold * std::max(8.f, 0.33f * n))
        return false;
    mask.resize(n);
    for (size_t i = 0; i < n; ++i)
        mask[i] = pairs[i].error(axis) <= threshold;
    return true;
}

}
