#pragma once
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace vio_replay {
// Retain the last fed sample as lookahead. Supply a sample strictly after the
// current estimated IMU boundary, just like the upstream camera queue.
template<class Samples, class Feed>
bool feedImuThrough(const Samples& samples, std::size_t& next, double target, Feed feed) {
  if (!std::isfinite(target) || next > samples.size())
    throw std::invalid_argument("invalid IMU feed boundary/cursor");
  while (next < samples.size() &&
         (next == 0 || samples[next - 1].timestamp_ns * 1e-9 <= target)) {
    feed(samples[next]);
    ++next;
  }
  return next > 0 && samples[next - 1].timestamp_ns * 1e-9 > target;
}
}  // namespace vio_replay
