// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <utility>

namespace tidesense_openvins {

// feed_monocular runs synchronously on the thread feeding the camera. The
// standalone dataset runner does not supply a prior and keeps its old limits.
struct FlowPrior {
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
    void seed(Camera &camera, Points &next, int width, int height) const
    {
        if (!valid)
            return;
        for (auto &key : next) {
            const auto uv = camera.undistort_cv(key.pt);
            const Eigen::Vector3f ray = rotation * Eigen::Vector3f(uv.x, uv.y, 1);
            if (!(ray.z() > 0))
                continue;
            const auto pixel = camera.distort_cv({ray.x() / ray.z(), ray.y() / ray.z()});
            if (pixel.x >= 0 && pixel.x < width && pixel.y >= 0 && pixel.y < height)
                key.pt = pixel;
        }
    }
};

inline thread_local FlowPrior flow_prior;

class GyroFlow {
public:
    template<class Sample>
    void push(const Sample &sample)
    {
        samples_.push_back({sample.timestamp, sample.wm.template cast<double>(), sample.am.template cast<double>()});
        while (samples_.size() > 2 && sample.timestamp - samples_[1].time > 0.5)
            samples_.pop_front();
    }

    template<class State>
    void prepare(double target, const State &state, bool initialized)
    {
        flow_prior.ransac_iterations = 64;
        flow_prior.valid = false;
        const double start = std::exchange(last_target_, target);
        if (!initialized || start < 0 || target <= start || target - start > 0.5 || samples_.size() < 2)
            return;
        while (samples_.size() > 2 && samples_[1].time <= start)
            samples_.pop_front();
        if (samples_.front().time > start || samples_.back().time < target)
            return;

        // Use the same raw-sensor bias and intrinsic convention as Propagator.
        const auto model = state._options.imu_model;
        const Eigen::Matrix3d gyro = state._calib_imu_GYROtoIMU->Rot().template cast<double>() *
            State::Dm(model, state._calib_imu_dw->value()).template cast<double>();
        const Eigen::Matrix3d sensitivity = State::Tg(state._calib_imu_tg->value()).template cast<double>() *
            state._calib_imu_ACCtoIMU->Rot().template cast<double>() *
            State::Dm(model, state._calib_imu_da->value()).template cast<double>();
        const Eigen::Vector3d bg = state._imu->bias_g().template cast<double>();
        const Eigen::Vector3d ba = state._imu->bias_a().template cast<double>();
        const Eigen::Matrix3d imu_to_cam = state._calib_IMUtoCAM.at(0)->Rot().template cast<double>();

        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        for (size_t i = 1; i < samples_.size(); ++i) {
            const auto &a = samples_[i - 1];
            const auto &b = samples_[i];
            const double dt = b.time - a.time;
            if (!(dt > 0 && dt <= 0.010))
                return;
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
                return;
            if (angle > 1e-12)
                rotation = Eigen::AngleAxisd(angle, delta / angle) * rotation;
        }
        // Ignore subpixel gyro jitter around rest.
        if (3.0 - rotation.trace() < 1e-6)
            return;
        flow_prior.rotation = (imu_to_cam * rotation * imu_to_cam.transpose()).cast<float>();
        flow_prior.valid = flow_prior.rotation.allFinite();
        predicted_ += flow_prior.valid;
    }

    uint64_t predicted_frames() const { return predicted_; }

private:
    struct SamplePair {
        double time;
        Eigen::Vector3d w, a;
    };
    std::deque<SamplePair> samples_;
    double last_target_ = -1;
    uint64_t predicted_ = 0;
};

} // namespace tidesense_openvins
