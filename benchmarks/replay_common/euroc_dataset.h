#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace vio_replay {

struct ImuSample {
  std::int64_t timestamp_ns = 0;
  double wx = 0.0;
  double wy = 0.0;
  double wz = 0.0;
  double ax = 0.0;
  double ay = 0.0;
  double az = 0.0;
};

struct CameraFrame {
  std::int64_t timestamp_ns = 0;
  std::filesystem::path left_path;
  std::filesystem::path right_path;
};

struct Dataset {
  std::filesystem::path mav0;
  std::vector<ImuSample> imu;
  std::vector<CameraFrame> frames;
};

Dataset loadEuroc(const std::filesystem::path &root, bool stereo);
cv::Mat loadGrayImage(const std::filesystem::path &path);

}  // namespace vio_replay
