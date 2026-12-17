// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace tidesense_openvins {

// Short-lived camera-frame depths for LK only. Never enter the filter as measurements.
class FlowDepth {
    using V = Eigen::Vector3f;
    struct Sample {
        size_t id;
        V bearing;
        float inverse_range;
    };
    std::vector<Sample> samples_;
    V plane_ = V::Zero();
    bool plane_valid_ = false;
    double timestamp_ = -1;

public:
    bool translate = false, adaptive = false;
    V translation = V::Zero();
    std::vector<unsigned char> shallow;
    size_t seeded = 0;

    void begin(double start, double target)
    {
        if (timestamp_ != start || target <= start || target - start > .12 || translation.isZero())
            samples_.clear();
        timestamp_ = target;
        translation.setZero();
        plane_valid_ = false;
        shallow.clear();
        seeded = 0;
    }

    // After LK and geometric rejection, triangulate in the new camera frame.
    // R*a * old_range + t = b * new_range. Reject near-parallel rays and
    // large orthogonal residuals before using these depths on the next image.
    void observe(size_t id, const V &rotated, const V &current)
    {
        if (translation.isZero())
            return;
        const V a = rotated.normalized(), b = current.normalized();
        const V n = b.cross(a);
        const float den = n.squaredNorm();
        if (den < .000144f)
            return;
        const float range = translation.cross(a).dot(n) / den;
        const float old_range = (range * b - translation).dot(a);
        if (range > .25f && range < 100 && old_range > .25f &&
            std::abs(translation.dot(n)) < .006f * range * std::sqrt(den))
            samples_.push_back({id, b, 1.f / range});
    }

    // A plane has inverse range n.dot(bearing). A dominant surface can also
    // predict new corners, which do not have two observations of their own.
    void fit()
    {
        if (samples_.size() < 12 || translation.isZero())
            return;
        uint32_t rng = 1234;
        auto draw = [&]() -> const Sample & {
            rng = rng * 1664525u + 1013904223u;
            return samples_[(uint64_t(rng) * samples_.size()) >> 32];
        };
        float best = 0;
        for (int k = 0; k < 32; ++k) {
            const auto &a = draw(), &b = draw(), &c = draw();
            const V bc = b.bearing.cross(c.bearing);
            const float det = a.bearing.dot(bc);
            if (std::abs(det) < .04f)
                continue;
            const V plane = (a.inverse_range * bc + b.inverse_range * c.bearing.cross(a.bearing) +
                             c.inverse_range * a.bearing.cross(b.bearing)) / det;
            float score = 0;
            for (const auto &s : samples_) {
                const float error = (plane.dot(s.bearing) - s.inverse_range) / s.inverse_range;
                score += std::max(0.f, 1.f - 36.f * error * error);
            }
            if (score > best) {
                best = score;
                plane_ = plane;
            }
        }
        plane_valid_ = best >= .55f * samples_.size();
    }

    // Return the new ray, falling back to the rotation seed when uncertain.
    V predict(size_t index, size_t id, const V &ray, const V &rotated, float focal)
    {
        if (translation.isZero())
            return rotated;
        const V bearing = ray.normalized();
        const float model = plane_valid_ ? plane_.dot(bearing) : 0;
        const auto it = std::find_if(samples_.begin(), samples_.end(), [id](const Sample &s) { return s.id == id; });
        const float rho = it == samples_.end() ? model : it->inverse_range;
        if (!(rho > .01f && rho < 4.f))
            return rotated;
        const bool supported = plane_valid_ && std::abs(model - rho) < .12f * rho;
        const V r = rotated.normalized();
        const V shifted = r + translation * rho;
        const float motion = focal * r.cross(translation).norm() * rho;
        if (!(shifted.z() > .08f && motion < 200))
            return rotated;
        if (adaptive && (motion < 3.f || (translate && supported && motion < 80.f)))
            shallow[index] = 1;
        if (!translate)
            return rotated;
        ++seeded;
        return shifted;
    }

    void consume() { samples_.clear(); }
};

} // namespace tidesense_openvins
