// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "flow-depth.h"
#include <Eigen/Geometry>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

namespace tidesense_openvins {

// feed_monocular runs synchronously on the thread feeding the camera. The
// standalone dataset runner does not supply a prior and keeps its old limits.
struct FlowPrior {
    FlowDepth depth;
    int ransac_iterations = 1000;
    bool valid = false;
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();

    // Only change point creation during motion. Preserve the original
    // detector and disparity statistics during startup and near rest.
    bool turning() const
    {
        constexpr float one_degree_trace = 2.9996954f; // 1 + 2*cos(1 degree)
        return valid && rotation.trace() < one_degree_trace;
    }

    template<class Camera, class Points>
    void seed(Camera &camera, const std::vector<size_t> &ids, Points &next, int width, int height)
    {
        if (!valid)
            return;
        const bool moving = !depth.translation.isZero();
        if (moving) {
            depth.fit();
            if (depth.adaptive)
                depth.shallow.assign(next.size(), 0);
        }
        const float focal = moving ? static_cast<float>(camera.get_K()(0, 0)) : 0;
        for (size_t i = 0; i < next.size(); ++i) {
            auto &key = next[i];
            const auto uv = camera.undistort_cv(key.pt);
            const Eigen::Vector3f original(uv.x, uv.y, 1);
            Eigen::Vector3f ray = rotation * original;
            if (moving)
                ray = depth.predict(i, ids[i], original, ray, focal);
            if (!(ray.z() > 0))
                continue;
            const auto pixel = camera.distort_cv({ray.x() / ray.z(), ray.y() / ray.z()});
            if (pixel.x >= 0 && pixel.x < width && pixel.y >= 0 && pixel.y < height)
                key.pt = pixel;
            else if (!depth.shallow.empty())
                depth.shallow[i] = 0;
        }
        depth.consume();
    }
};

inline thread_local FlowPrior flow_prior;

class GyroFlow {
public:
    explicit GyroFlow(double gravity = 9.81) : gravity_(gravity)
    {
        flow_prior = FlowPrior{};
        const char *translate = std::getenv("OPENVINS_FLOW_TRANSLATION");
        const char *adaptive = std::getenv("OPENVINS_IVE_ADAPTIVE");
        flow_prior.depth.translate = translate && std::strcmp(translate, "1") == 0;
        flow_prior.depth.adaptive = adaptive && std::strcmp(adaptive, "1") == 0;
    }

    template<class Sample>
    void push(const Sample &sample)
    {
        samples_.push_back({sample.timestamp, sample.wm.template cast<double>(), sample.am.template cast<double>()});
        while (samples_.size() > 2 && sample.timestamp - samples_[1].time > 0.5)
            samples_.pop_front();
    }

    // Value-only copy. No pointer into a mutable filter state crosses threads.
    struct Snapshot {
        Eigen::Matrix3d gyro, sensitivity, accel, imu_to_cam;
        Eigen::Vector3d bg, ba, velocity, gravity, offset;
        double time;
    };

    template<class State>
    Snapshot snapshot(const State &state) const
    {
        Snapshot out;
        // Use the same raw-sensor bias and intrinsic convention as Propagator.
        const auto model = state._options.imu_model;
        out.gyro = state._calib_imu_GYROtoIMU->Rot().template cast<double>() *
            State::Dm(model, state._calib_imu_dw->value()).template cast<double>();
        out.sensitivity = State::Tg(state._calib_imu_tg->value()).template cast<double>() *
            state._calib_imu_ACCtoIMU->Rot().template cast<double>() *
            State::Dm(model, state._calib_imu_da->value()).template cast<double>();
        out.bg = state._imu->bias_g().template cast<double>();
        out.ba = state._imu->bias_a().template cast<double>();
        out.imu_to_cam = state._calib_IMUtoCAM.at(0)->Rot().template cast<double>();

        out.accel = state._calib_imu_ACCtoIMU->Rot().template cast<double>() *
            State::Dm(model, state._calib_imu_da->value()).template cast<double>();
        out.offset = state._calib_IMUtoCAM.at(0)->pos().template cast<double>();
        const Eigen::Matrix3d initial = state._imu->Rot().template cast<double>();
        out.velocity = initial * state._imu->vel().template cast<double>();
        out.gravity = gravity_ * initial.col(2);
        out.time = state._timestamp + state._calib_dt_CAMtoIMU->value()(0);
        return out;
    }

    template<class State>
    void prepare(double target, const State &state, bool initialized)
    {
        prepare(target, snapshot(state), initialized);
    }

    void prepare(double target, const Snapshot &state, bool initialized)
    {
        flow_prior.ransac_iterations = 64;
        flow_prior.valid = false;
        const double start = std::exchange(last_target_, target);
        auto &depth = flow_prior.depth;
        depth.begin(start, target);
        if (!initialized || start < 0 || target <= start || target - start > 0.5 || samples_.size() < 2)
            return;
        if (samples_.front().time > start || samples_.back().time < target)
            return;

        bool propagate = (depth.translate || depth.adaptive) && target - start <= .12;
        Eigen::Vector3d velocity = state.velocity, gravity = state.gravity;
        Eigen::Vector3d displacement = Eigen::Vector3d::Zero();
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();

        // If the preceding correction is still running, advance the last
        // completed velocity and gravity to the source image. Reset the
        // displacement and rotation so LK only predicts the current pair.
        if (propagate && std::abs(state.time - start) >= .002) {
            propagate = state.time < start && start - state.time <= .12 && samples_.front().time <= state.time &&
                integrate(state.time, start, state, true, rotation, velocity, gravity, displacement);
            if (propagate) {
                velocity = rotation * velocity;
                gravity = rotation * gravity;
            }
            rotation.setIdentity();
            displacement.setZero();
        }
        if (!integrate(start, target, state, propagate, rotation, velocity, gravity, displacement))
            return;
        const auto &imu_to_cam = state.imu_to_cam;
        if (propagate) {
            const auto &offset = state.offset;
            const Eigen::Vector3d t = offset - imu_to_cam * rotation * (imu_to_cam.transpose() * offset + displacement);
            if (t.allFinite() && t.norm() > .015 && t.norm() < 3.)
                depth.translation = t.cast<float>();
        }
        // Pure translation can still provide an LK prior.
        if (3.0 - rotation.trace() < 1e-6 && depth.translation.isZero())
            return;
        flow_prior.rotation = (imu_to_cam * rotation * imu_to_cam.transpose()).cast<float>();
        flow_prior.valid = flow_prior.rotation.allFinite();
        predicted_ += flow_prior.valid;
    }

    uint64_t predicted_frames() const { return predicted_; }

private:
    bool integrate(double start, double target, const Snapshot &state, bool propagate,
                   Eigen::Matrix3d &rotation, Eigen::Vector3d &velocity, const Eigen::Vector3d &gravity,
                   Eigen::Vector3d &displacement) const
    {
        const auto &gyro = state.gyro;
        const auto &sensitivity = state.sensitivity;
        const auto &accel = state.accel;
        const auto &bg = state.bg;
        const auto &ba = state.ba;
        for (size_t i = 1; i < samples_.size(); ++i) {
            const auto &a = samples_[i - 1];
            const auto &b = samples_[i];
            if (b.time <= start) continue;
            if (a.time >= target) break;
            const double dt = b.time - a.time;
            if (!(dt > 0 && dt <= 0.010))
                return false;
            // Clip the boundary samples to the two actual IMU-time image stamps.
            const double begin = std::max(start, a.time);
            const double end = std::min(target, b.time);
            if (end <= begin)
                continue;
            const double alpha = (0.5 * (begin + end) - a.time) / dt;
            const Eigen::Vector3d w = a.w + alpha * (b.w - a.w) - bg;
            const Eigen::Vector3d acc = a.a + alpha * (b.a - a.a) - ba;
            // A static ray rotates opposite to the body, newest increment on the left.
            const Eigen::Vector3d delta = gyro * (w - sensitivity * acc) * (begin - end);
            const double angle = delta.norm();
            if (!std::isfinite(angle))
                return false;
            if (propagate) {
                const double h = end - begin;
                const Eigen::Vector3d a0 = rotation.transpose() * (accel * acc) - gravity;
                displacement += h * (velocity + .5 * h * a0);
                velocity += h * a0;
            }
            if (angle > 1e-12)
                rotation = Eigen::AngleAxisd(angle, delta / angle) * rotation;
        }
        return true;
    }

    struct SamplePair {
        double time;
        Eigen::Vector3d w, a;
    };
    std::deque<SamplePair> samples_;
    double gravity_;
    double last_target_ = -1;
    uint64_t predicted_ = 0;
};

} // namespace tidesense_openvins
