#include "imu_feed.h"
#include <cstdint>
#include <limits>
#include <vector>

int main() {
  struct Sample { std::int64_t timestamp_ns; };
  const std::vector<Sample> samples{{0}, {1000000000}, {2000000000}, {3000000000}};
  std::size_t next = 0;
  std::vector<std::int64_t> fed;
  auto feed = [&](const Sample& s) { fed.push_back(s.timestamp_ns); };
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("IMU feed regression"); };
  require(vio_replay::feedImuThrough(samples, next, 0.5, feed) && next == 2);
  require(vio_replay::feedImuThrough(samples, next, 0.1, feed) && next == 2);
  require(vio_replay::feedImuThrough(samples, next, 1.0, feed) && next == 3);
  require(vio_replay::feedImuThrough(samples, next, 2.5, feed) && next == 4);
  require(!vio_replay::feedImuThrough(samples, next, 3.0, feed));
  require(fed == std::vector<std::int64_t>({0, 1000000000, 2000000000, 3000000000}));
  require(vio_replay::feedImuThrough(samples, next, 2.0, feed) && fed.size() == 4);
  std::size_t empty_next = 0;
  require(!vio_replay::feedImuThrough(std::vector<Sample>{}, empty_next, 1.0, feed));
  bool rejected = false;
  try { vio_replay::feedImuThrough(samples, next, std::numeric_limits<double>::quiet_NaN(), feed); }
  catch (const std::invalid_argument&) { rejected = true; }
  require(rejected);
  rejected = false;
  next = samples.size() + 1;
  try { vio_replay::feedImuThrough(samples, next, 1.0, feed); }
  catch (const std::invalid_argument&) { rejected = true; }
  require(rejected);
}
