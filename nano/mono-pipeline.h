// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "core/VioManager.h"
#include "state/State.h"
#include "track/MonoTracks.h"
#include "utils/replay_profile.h"
#include "utils/sensor_data.h"
#include "frame-worker.h"
#include "gyro-flow.h"

#include <stdexcept>

namespace tidesense_openvins {

class MonoPipeline {
public:
    using Clock = std::chrono::steady_clock;
    struct Frame {
        uint64_t stamp;
        ov_core::CameraData camera;
        std::vector<ov_core::ImuData> imu;
        ov_core::MonoTracks tracks;
        Clock::time_point start, tracked, backend, end;
        double snapshot_time = -1;
        double decode_ms = 0;
        decltype(replay_profile::elapsed) stages{};
    };

    static bool requested()
    {
        const char *mode = std::getenv("OPENVINS_DUAL_CORE");
        if (!mode || !std::strcmp(mode, "0")) return false;
        if (!std::strcmp(mode, "1")) return true;
        throw std::invalid_argument("OPENVINS_DUAL_CORE must be 0 or 1");
    }

    MonoPipeline(ov_msckf::VioManager &vio, const ov_msckf::VioManagerOptions &params,
                 GyroFlow *flow, bool gyro, std::function<void(const Frame &)> output)
        : vio_(vio), flow_(flow), gyro_(gyro), output_(std::move(output)),
          worker_([this](Frame &frame) { correct(frame); })
    {
        const auto &opts = params.state_options;
        if (opts.num_cameras != 1 || !params.use_klt || params.use_aruco || params.downsample_cameras ||
            params.use_multi_threading_subs || opts.do_calib_camera_intrinsics || opts.do_calib_camera_timeoffset)
            throw std::invalid_argument("Dual core requires synchronous mono KLT with fixed intrinsics and time offset");
#ifndef OPENVINS_DISABLE_ACTIVE_RETRIANGULATION
        throw std::invalid_argument("Dual core requires active retriangulation disabled");
#endif
        offset_ = vio_.get_state()->_calib_dt_CAMtoIMU->value()(0);
    }

    double target(double timestamp) const { return timestamp + offset_; }

    void push(const ov_core::ImuData &sample)
    {
        if (flow_ && gyro_) flow_->push(sample);
        samples_.push_back(sample);
    }

    void submit(uint64_t stamp, const ov_core::CameraData &camera, Clock::time_point start, double decode_ms = 0)
    {
        if (stamp <= last_stamp_) throw std::runtime_error("Out-of-order pipeline input");
        last_stamp_ = stamp;
        Frame frame;
        frame.stamp = stamp;
        frame.decode_ms = decode_ms;
        frame.start = start;
        frame.camera = camera;
        frame.imu.swap(samples_);
        replay_profile::elapsed.fill(0);
        // Initialization changes the tracker quota. Keep it on the camera
        // thread until a complete filter update has been published.
        if (!running_) {
            for (const auto &sample : frame.imu) vio_.feed_measurement_imu(sample);
            if (flow_) flow_->prepare(target(camera.timestamp), *vio_.get_state(), gyro_ && vio_.initialized_time() >= 0);
            vio_.feed_measurement_camera(camera);
            frame.end = frame.backend = frame.tracked = Clock::now();
            output_(frame);
            if (vio_.initialized()) {
                publish();
                running_ = true;
            }
            return;
        }

        if (flow_) {
            GyroFlow::Snapshot state;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                state = snapshot_;
            }
            frame.snapshot_time = state.time;
            flow_->prepare(target(camera.timestamp), state, gyro_);
        }
        vio_.track_mono(camera, frame.tracks);
        frame.tracked = Clock::now();
        frame.stages = replay_profile::elapsed;
        // No image buffers are needed by the backend. Retain timestamps
        // and sensor IDs for propagation, ZUPT and marginalization.
        frame.camera.images.clear();
        frame.camera.masks.clear();
        worker_.submit(std::move(frame));
    }

    void drain() { worker_.drain(); }

private:
    void publish()
    {
        if (!flow_) return;
        auto state = flow_->snapshot(*vio_.get_state());
        std::lock_guard<std::mutex> lock(state_mutex_);
        snapshot_ = std::move(state);
    }

    void correct(Frame &frame)
    {
        frame.backend = Clock::now();
        replay_profile::elapsed = frame.stages;
        for (const auto &sample : frame.imu) vio_.feed_measurement_imu(sample);
        vio_.feed_tracked_mono(frame.camera, frame.tracks);
        publish();
        frame.end = Clock::now();
        output_(frame);
    }

    ov_msckf::VioManager &vio_;
    GyroFlow *flow_;
    bool gyro_;
    std::function<void(const Frame &)> output_;
    std::vector<ov_core::ImuData> samples_;
    double offset_;
    uint64_t last_stamp_ = 0;
    bool running_ = false;
    std::mutex state_mutex_;
    GyroFlow::Snapshot snapshot_;
    FrameWorker<Frame> worker_; // Join before destroying output or snapshot.
};

} // namespace tidesense_openvins
