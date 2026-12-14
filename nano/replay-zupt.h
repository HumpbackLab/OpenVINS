#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>

#include "core/VioManager.h"
#include "feat/FeatureHelper.h"
#include "state/Propagator.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "track/TrackBase.h"

namespace tidesense_openvins {

class ReplayVioManager : public ov_msckf::VioManager {
public:
  using VioManager::VioManager;

  std::shared_ptr<ov_core::FeatureDatabase> feature_database() {
    return trackFEATS->get_feature_database();
  }
};

class StationaryUpdate {
public:
  explicit StationaryUpdate(const char *path) : log(path) {
    if (!log) throw std::runtime_error("Cannot open stationary detector log");
    log << "timestamp_ns,features,disparity_px,gyro_rms_rad_s,accel_std_m_s2,gravity_delta_m_s2,eligible,stationary,update,speed_before,speed_after\n";
    log.precision(12);
  }

  void feed(const ov_core::ImuData &measurement) {
    imu.push_back(measurement);
    while (imu.size() > 2 && imu[1].timestamp < measurement.timestamp - 0.55)
      imu.pop_front();
  }

  void update(ReplayVioManager &vio, std::int64_t ns, double time, double imu_time) {
    const auto state = vio.get_state();
    if (!vio.initialized() || state->_timestamp != time)
      return;
    Eigen::Vector3d acc_mean = Eigen::Vector3d::Zero();
    double accel_sq = 0, gyro_sq = 0;
    std::size_t count = 0;
    double first = imu_time, last = 0;
    for (const auto &sample : imu) {
      if (sample.timestamp < imu_time - 0.35 || sample.timestamp > imu_time) continue;
      first = std::min(first, sample.timestamp);
      last = sample.timestamp;
      acc_mean += sample.am;
      accel_sq += sample.am.squaredNorm();
      gyro_sq += sample.wm.squaredNorm();
      ++count;
    }
    if (count < 10 || last - first < 0.30 || imu_time - last > 0.04) return;
    acc_mean /= count;
    const double gravity_delta = std::abs(acc_mean.norm() - 9.80665);
    const double accel_std = std::sqrt(std::max(0.0, accel_sq / count - acc_mean.squaredNorm()));
    const double gyro_rms = std::sqrt(gyro_sq / count);

    const auto clone = state->_clones_IMU.upper_bound(time - 0.15);
    double disparity = -1, spread = -1;
    int features = 0;
    if (clone != state->_clones_IMU.begin()) {
      const double past = std::prev(clone)->first;
      if (time - past <= 0.25)
        ov_core::FeatureHelper::compute_disparity(vio.feature_database(), past, time, disparity, spread, features);
    }
    const bool has_flow = features >= 16 && std::isfinite(disparity);
    if (gyro_rms > 0.10 || accel_std > 0.55) {
      if (motion_since < 0) motion_since = time;
      if (time - motion_since >= 0.25) seen_motion = true;
    } else {
      motion_since = -1;
    }

    // Require optical and inertial agreement before constraining velocity.
    const bool quiet = seen_motion && has_flow && disparity < 0.75 &&
      gyro_rms < 0.045 && accel_std < 0.18 && gravity_delta < 0.35;
    if (!quiet || time - last_quiet > 0.10) quiet_since = -1;
    if (quiet) {
      if (quiet_since < 0) quiet_since = time;
      last_quiet = time;
    }
    const bool stationary = quiet && time - quiet_since >= 0.35;
    const double before = state->_imu->vel().norm();
    const bool apply = stationary && time - last_update >= 0.095;
    if (apply) {
      using Scalar = decltype(ov_msckf::StateHelper::get_full_covariance(state))::Scalar;
      const Eigen::Matrix<Scalar, 3, 3> h = Eigen::Matrix<Scalar, 3, 3>::Identity();
      const Eigen::Matrix<Scalar, 3, 1> residual = -state->_imu->vel().cast<Scalar>();
      ov_msckf::StateHelper::EKFUpdate(state, {state->_imu->v()}, h, residual,
                                         (h * Scalar(0.035 * 0.035)).eval());
      vio.get_propagator()->invalidate_cache();
      last_update = time;
    }
    log << ns << ',' << features << ',' << disparity << ',' << gyro_rms << ',' << accel_std << ','
        << gravity_delta << ',' << seen_motion << ',' << stationary << ',' << apply << ','
        << before << ',' << state->_imu->vel().norm() << '\n';
  }

private:
  std::deque<ov_core::ImuData> imu;
  std::ofstream log;
  bool seen_motion = false;
  double motion_since = -1;
  double quiet_since = -1;
  double last_quiet = -1;
  double last_update = -1;
};

} // namespace tidesense_openvins
