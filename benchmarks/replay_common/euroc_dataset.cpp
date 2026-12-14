#include "euroc_dataset.h"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include <opencv2/imgcodecs.hpp>

namespace vio_replay {
namespace {

std::filesystem::path findMav0(const std::filesystem::path &root) {
  const std::filesystem::path direct = root.filename() == "mav0" ? root : root / "mav0";
  if (std::filesystem::is_regular_file(direct / "cam0/data.csv")) {
    return direct;
  }
  if (std::filesystem::is_directory(root)) {
    for (const auto &entry : std::filesystem::directory_iterator(root)) {
      const auto nested = entry.path() / "mav0";
      if (std::filesystem::is_regular_file(nested / "cam0/data.csv")) {
        return nested;
      }
    }
  }
  throw std::runtime_error("EuRoC mav0 directory not found under " + root.string());
}

std::vector<std::string> splitCsv(const std::string &line) {
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

std::vector<std::pair<std::int64_t, std::string>> loadCameraCsv(
    const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot open " + path.string());
  }
  std::vector<std::pair<std::int64_t, std::string>> rows;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') {
      continue;
    }
    const auto fields = splitCsv(line);
    if (fields.size() < 2) {
      throw std::runtime_error("malformed camera CSV row in " + path.string());
    }
    rows.emplace_back(std::stoll(fields[0]), fields[1]);
  }
  return rows;
}

std::vector<ImuSample> loadImuCsv(const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("cannot open " + path.string());
  }
  std::vector<ImuSample> rows;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') {
      continue;
    }
    const auto fields = splitCsv(line);
    if (fields.size() < 7) {
      throw std::runtime_error("malformed IMU CSV row in " + path.string());
    }
    rows.push_back({std::stoll(fields[0]), std::stod(fields[1]),
                    std::stod(fields[2]), std::stod(fields[3]),
                    std::stod(fields[4]), std::stod(fields[5]),
                    std::stod(fields[6])});
  }
  return rows;
}

}  // namespace

Dataset loadEuroc(const std::filesystem::path &root, bool stereo) {
  Dataset dataset;
  dataset.mav0 = findMav0(root);
  dataset.imu = loadImuCsv(dataset.mav0 / "imu0/data.csv");
  const auto left = loadCameraCsv(dataset.mav0 / "cam0/data.csv");
  std::unordered_map<std::int64_t, std::string> right;
  if (stereo) {
    for (const auto &[timestamp, filename] :
         loadCameraCsv(dataset.mav0 / "cam1/data.csv")) {
      right.emplace(timestamp, filename);
    }
  }
  dataset.frames.reserve(left.size());
  for (const auto &[timestamp, filename] : left) {
    CameraFrame frame;
    frame.timestamp_ns = timestamp;
    frame.left_path = dataset.mav0 / "cam0/data" / filename;
    if (stereo) {
      const auto match = right.find(timestamp);
      if (match == right.end()) {
        continue;
      }
      frame.right_path = dataset.mav0 / "cam1/data" / match->second;
    }
    dataset.frames.push_back(std::move(frame));
  }
  if (dataset.frames.empty() || dataset.imu.empty()) {
    throw std::runtime_error("EuRoC dataset has no synchronized camera/IMU data");
  }
  return dataset;
}

cv::Mat loadGrayImage(const std::filesystem::path &path) {
  cv::Mat image = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    throw std::runtime_error("cannot decode image " + path.string());
  }
  return image;
}

}  // namespace vio_replay
