#pragma once

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace vio_replay {

struct LatencySummary {
  double mean = 0.0;
  double p50 = 0.0;
  double p95 = 0.0;
  double maximum = 0.0;
};

inline LatencySummary summarize(std::vector<double> values) {
  if (values.empty()) {
    throw std::runtime_error("no measured replay cycles");
  }
  std::sort(values.begin(), values.end());
  auto percentile = [&](double fraction) {
    const double rank = fraction * static_cast<double>(values.size() - 1);
    const auto lower = static_cast<std::size_t>(std::floor(rank));
    const auto upper = static_cast<std::size_t>(std::ceil(rank));
    return values[lower] + (values[upper] - values[lower]) *
                               (rank - static_cast<double>(lower));
  };
  return {std::accumulate(values.begin(), values.end(), 0.0) /
              static_cast<double>(values.size()),
          percentile(0.50), percentile(0.95), values.back()};
}

}  // namespace vio_replay
