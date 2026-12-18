#include "mixed-covariance.h"
#include "mono-pipeline.h"
#include <atomic>
#include "replay-ros2.h"
#include "replay-zupt.h"
#include "euroc_dataset.h"
#include "latency_stats.h"
#include "output_silencer.h"
#include "imu_feed.h"
#include "utils/replay_profile.h"

#include "core/VioManager.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "update/UpdaterMSCKF.h"
#include "utils/dataset_reader.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

#include <chrono>
#include <cmath>
#include <ctime>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef OPENVINS_ACTIVE_RETRIANGULATION
#define OPENVINS_ACTIVE_RETRIANGULATION 1
#endif

namespace {
using Clock = std::chrono::steady_clock;

struct Options {
  std::filesystem::path dataset;
  std::filesystem::path config;
  bool stereo = true;
  bool native_init = true;
  bool allow_uninitialized = false;
  bool json = false;
  int samples = 50;
  int warmup = 5;
  int max_frames = 0;
  int opencv_threads = 1;
  int max_slam = -1;
  std::filesystem::path trajectory;
  std::filesystem::path stage_timing;
};

struct StageTiming {
  double tracking_ms = 0.0;
  double propagation_ms = 0.0;
  double msckf_ms = 0.0;
  double slam_update_ms = 0.0;
  double slam_delayed_ms = 0.0;
  double retriangulation_marginalization_ms = 0.0;
  double total_ms = 0.0;
};

int integer(const char *text, const char *name, bool zero = false) {
  char *end = nullptr;
  const long value = std::strtol(text, &end, 10);
  if (*text == '\0' || *end != '\0' || value < (zero ? 0 : 1))
    throw std::runtime_error(std::string("invalid ") + name);
  return static_cast<int>(value);
}

Options parse(int argc, char **argv) {
  Options out;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() { if (++i >= argc) throw std::runtime_error("missing value for " + arg); return argv[i]; };
    if (arg == "--dataset") out.dataset = value();
    else if (arg == "--config-dir") out.config = value();
    else if (arg == "--profile") {
      const std::string profile = value();
      if (profile == "mono") out.stereo = false;
      else if (profile == "stereo") out.stereo = true;
      else throw std::runtime_error("profile must be mono or stereo");
    } else if (arg == "--samples") out.samples = integer(value(), "samples", true);
    else if (arg == "--warmup") out.warmup = integer(value(), "warmup", true);
    else if (arg == "--max-frames") out.max_frames = integer(value(), "max-frames", true);
    else if (arg == "--opencv-threads") out.opencv_threads = integer(value(), "opencv-threads", true);
    else if (arg == "--max-slam") out.max_slam = integer(value(), "max-slam", true);
    else if (arg == "--trajectory") out.trajectory = value();
    else if (arg == "--stage-timing") out.stage_timing = value();
    else if (arg == "--native-init") out.native_init = true;
    else if (arg == "--gt-init") out.native_init = false;
    else if (arg == "--allow-uninitialized") out.allow_uninitialized = true;
    else if (arg == "--json") out.json = true;
    else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: " << argv[0] << " --dataset DIR [--profile mono|stereo] [--samples N]\n"
                   "       [--warmup N] [--max-frames N] [--native-init (default)|--gt-init] [--trajectory FILE]\n"
                   "       [--stage-timing FILE] [--max-slam N]\n"
                   "Use --samples 0 to replay the entire dataset.\n"
                   "Image decode is reported separately and excluded from VIO latency.\n";
      std::exit(0);
    } else throw std::runtime_error("unknown option: " + arg);
  }
  if (out.dataset.empty()) throw std::runtime_error("--dataset is required");
  return out;
}

double milliseconds(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double, std::milli>(b - a).count();
}

std::filesystem::path configDir(const Options &options, const char *program) {
  std::vector<std::filesystem::path> candidates;
  if (!options.config.empty()) candidates.push_back(options.config);
  std::error_code error;
  const auto executable = std::filesystem::read_symlink("/proc/self/exe", error);
  if (!error) {
    candidates.push_back(executable.parent_path() / "share/openvins/euroc_mav");
    candidates.push_back(executable.parent_path().parent_path() / "share/openvins/euroc_mav");
  }
  candidates.push_back(std::filesystem::absolute(program).parent_path() / "share/openvins/euroc_mav");
  candidates.emplace_back(OPENVINS_CONFIG_DIR);
  for (const auto &candidate : candidates)
    if (std::filesystem::is_regular_file(candidate / "estimator_config.yaml")) return candidate;
  throw std::runtime_error("OpenVINS runtime config not found; use --config-dir");
}

std::vector<StageTiming> loadStageTimings(const std::filesystem::path &path,
                                          std::size_t samples) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot read OpenVINS stage timing: " + path.string());
  std::vector<StageTiming> rows;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') continue;
    std::stringstream stream(line);
    std::vector<double> values;
    std::string token;
    while (std::getline(stream, token, ',')) values.push_back(std::stod(token));
    if (values.size() != 6 && values.size() != 8)
      throw std::runtime_error("unexpected OpenVINS stage timing column count");
    if (values.size() == 8) {
      rows.push_back({1000.0 * values[1], 1000.0 * values[2],
                      1000.0 * values[3], 1000.0 * values[4],
                      1000.0 * values[5], 1000.0 * values[6],
                      1000.0 * values[7]});
    } else {
      rows.push_back({1000.0 * values[1], 1000.0 * values[2],
                      1000.0 * values[3], 0.0, 0.0,
                      1000.0 * values[4], 1000.0 * values[5]});
    }
  }
  if (rows.size() < samples)
    throw std::runtime_error("OpenVINS stage timing has fewer rows than measured samples");
  return {rows.end() - static_cast<std::ptrdiff_t>(samples), rows.end()};
}
}

static const char *backend_precision() {
#ifdef OPENVINS_FP32_BACKEND
  if (tidesense_openvins::mixed_covariance())
    return "mixed";
#endif
  return OPENVINS_BACKEND_PRECISION;
}

int main(int argc, char **argv) try {
  const Options options = parse(argc, argv);
  const auto dataset = vio_replay::loadEuroc(options.dataset, options.stereo);
  const auto config = configDir(options, argv[0]);
  std::optional<vio_replay::OutputSilencer> silencer;
  if (options.json) silencer.emplace();
  ov_core::Printer::setPrintLevel("WARNING");
  auto parser = std::make_shared<ov_core::YamlParser>((config / "estimator_config.yaml").string());
  ov_msckf::VioManagerOptions params;
  params.print_and_load(parser);
  if (!parser->successful()) throw std::runtime_error("OpenVINS configuration is incomplete");
  params.num_opencv_threads = options.opencv_threads;
  params.use_multi_threading_pubs = false;
  params.use_multi_threading_subs = false;
  params.use_aruco = false;
  if (options.max_slam >= 0) {
    params.state_options.max_slam_features = options.max_slam;
  }
  const std::filesystem::path stage_timing = options.stage_timing.empty()
      ? std::filesystem::temp_directory_path() /
            ("openvins_replay_stages_" + std::to_string(Clock::now().time_since_epoch().count()) + ".csv")
      : std::filesystem::absolute(options.stage_timing);
  params.record_timing_information = true;
  params.record_timing_filepath = stage_timing.string();
  if (!options.stereo) {
    params.use_stereo = false;
    params.state_options.num_cameras = 1;
    params.camera_intrinsics.erase(1); params.camera_extrinsics.erase(1); params.masks.erase(1);
  }
  if (const auto tracker = std::getenv("OPENVINS_TRACKER")) {
    const std::string name(tracker);
    if (name != "lk" && name != "orb") throw std::runtime_error("OPENVINS_TRACKER must be lk or orb");
    params.use_klt = name == "lk";
  }
  tidesense_openvins::ReplayVioManager vio(params);
  tidesense_openvins::ReplayRos2 ros2;
  std::unique_ptr<tidesense_openvins::StationaryUpdate> stationary;
  if (const auto path = std::getenv("OPENVINS_STATIONARY_LOG")) {
    if (options.stereo) throw std::runtime_error("Replay zero-velocity updates require mono input");
    stationary.reset(new tidesense_openvins::StationaryUpdate(path));
  }
  if (!options.native_init) {
    std::map<double, Eigen::Matrix<double, 17, 1>> gt;
    ov_core::DatasetReader::load_gt_file((dataset.mav0 / "state_groundtruth_estimate0/data.csv").string(), gt);
    Eigen::Matrix<double, 17, 1> initial;
    const double t0 = dataset.frames.front().timestamp_ns * 1e-9;
    if (!ov_core::DatasetReader::get_gt_state(t0, initial, gt)) throw std::runtime_error("ground truth unavailable; use --native-init");
    vio.initialize_with_gt(initial);
  }

  replay_profile::init();
  std::size_t imu_index = 0, eligible_frames = 0, processed = 0;
  std::vector<double> decode_ms, vio_ms, cpu_ms;
  std::ofstream trajectory;
  if (!options.trajectory.empty()) {
    trajectory.open(options.trajectory);
    if (!trajectory) throw std::runtime_error("cannot open trajectory output: " + options.trajectory.string());
    trajectory << "#frame_timestamp_ns,state_timestamp,qx,qy,qz,qw,px,py,pz,vx,vy,vz,cov_min_diag,cov_asym_max\n";
    trajectory << std::setprecision(17);
  }
  using Pipeline = tidesense_openvins::MonoPipeline;
  const bool dual = Pipeline::requested();
  std::atomic<std::size_t> measured{0};
  std::vector<double> periods, tracking;
  auto previous_end = Clock::now();
  auto previous_cpu = std::clock();
  auto output = [&](uint64_t stamp, double timestamp, double imu_target, Clock::time_point start,
                    std::clock_t cpu_start, double decode, double front_ms) {
    if (stationary) stationary->update(vio, stamp, timestamp, imu_target);
    const std::clock_t cpu_end = std::clock();
    const auto end = Clock::now();
    const double period = milliseconds(previous_end, end);
    previous_end = end;
    const double cpu_time = 1000.0 * static_cast<double>(cpu_end - (dual ? previous_cpu : cpu_start)) / CLOCKS_PER_SEC;
    previous_cpu = cpu_end;
    ros2.submit(vio, stamp, timestamp);
    if (trajectory && vio.initialized()) {
      const auto sample_state = vio.get_state();
      const auto q = sample_state->_imu->quat();
      const auto p = sample_state->_imu->pos();
      const auto v = sample_state->_imu->vel();
      const auto cov = ov_msckf::StateHelper::get_full_covariance(sample_state);
      const double cov_min_diag = static_cast<double>(cov.diagonal().minCoeff());
      const double cov_asym_max = static_cast<double>((cov - cov.transpose()).cwiseAbs().maxCoeff());
      trajectory << stamp << ',' << sample_state->_timestamp << ','
                 << q(0) << ',' << q(1) << ',' << q(2) << ',' << q(3) << ','
                 << p(0) << ',' << p(1) << ',' << p(2) << ','
                 << v(0) << ',' << v(1) << ',' << v(2) << ','
                 << cov_min_diag << ',' << cov_asym_max << '\n';
    }
    if (vio.initialized() || options.allow_uninitialized) ++eligible_frames;
    const bool measure = (vio.initialized() || options.allow_uninitialized) &&
                         eligible_frames > static_cast<std::size_t>(options.warmup);
    replay_profile::write(stamp, vio.initialized(), measure,
        decode, milliseconds(start, end),
        cpu_time, start, end);
    if (measure) {
      decode_ms.push_back(decode);
      vio_ms.push_back(milliseconds(start, end));
      cpu_ms.push_back(cpu_time);
      periods.push_back(period);
      tracking.push_back(front_ms);
      measured.store(vio_ms.size());
    }
  };
  std::unique_ptr<Pipeline> pipeline;
  if (dual) {
    // The generic replay keeps its original unseeded KLT. Live Nano and
    // sensor-equivalent replays pass a GyroFlow instance instead.
    const double offset = vio.get_state()->_calib_dt_CAMtoIMU->value()(0);
    pipeline = std::make_unique<Pipeline>(vio, params, nullptr, false, [&, offset](const Pipeline::Frame &result) {
      if (stationary)
        for (const auto &sample : result.imu) stationary->feed(sample);
      output(result.stamp, result.camera.timestamp, result.camera.timestamp + offset, result.start,
             0, result.decode_ms, milliseconds(result.start, result.tracked));
    });
  }
  for (const auto &frame : dataset.frames) {
    if (options.max_frames && processed >= static_cast<std::size_t>(options.max_frames)) break;
    replay_profile::elapsed.fill(0);
    const auto decode_start = Clock::now();
    cv::Mat left = vio_replay::loadGrayImage(frame.left_path);
    cv::Mat right;
    if (options.stereo) right = vio_replay::loadGrayImage(frame.right_path);
    const auto decode_end = Clock::now();
    const double timestamp = frame.timestamp_ns * 1e-9;
    const double imu_target = pipeline ? pipeline->target(timestamp) : timestamp + vio.get_state()->_calib_dt_CAMtoIMU->value()(0);
    const auto start = Clock::now();
    const std::clock_t cpu_start = std::clock();
    const bool imu_ready = vio_replay::feedImuThrough(dataset.imu, imu_index, imu_target, [&](const auto &sample) {
      ov_core::ImuData message;
      message.timestamp = sample.timestamp_ns * 1e-9;
      message.wm << sample.wx, sample.wy, sample.wz;
      message.am << sample.ax, sample.ay, sample.az;
      if (pipeline) {
        pipeline->push(message);
      } else {
        if (stationary) stationary->feed(message);
        vio.feed_measurement_imu(message);
      }
    });
    if (!imu_ready) throw std::runtime_error("IMU stream does not cover the current estimated camera boundary");
    ov_core::CameraData camera;
    camera.timestamp = timestamp;
    camera.sensor_ids = options.stereo ? std::vector<int>{0, 1} : std::vector<int>{0};
    camera.images = options.stereo ? std::vector<cv::Mat>{left, right} : std::vector<cv::Mat>{left};
    for (std::size_t i = 0; i < camera.images.size(); ++i) {
      const auto &image = camera.images[i];
      if (params.use_mask) camera.masks.push_back(params.masks.at(camera.sensor_ids[i]));
      else camera.masks.emplace_back(image.rows, image.cols, CV_8UC1, cv::Scalar(0));
    }
    ++processed;
    const double decode = milliseconds(decode_start, decode_end);
    if (pipeline) {
      pipeline->submit(frame.timestamp_ns, camera, start, decode);
    } else {
      vio.feed_measurement_camera(camera);
      output(frame.timestamp_ns, timestamp, imu_target, start, cpu_start, decode, 0);
    }
    // With one in flight, drain before issuing a frame beyond --samples.
    if (options.samples > 0 && measured.load() + 1 >= static_cast<std::size_t>(options.samples)) {
      if (pipeline) pipeline->drain();
      if (measured.load() >= static_cast<std::size_t>(options.samples)) break;
    }
  }
  if (pipeline) pipeline->drain();
  if (vio_ms.empty()) throw std::runtime_error("no measured frames; dataset may be too short to initialize");
  if (options.samples > 0 && vio_ms.size() != static_cast<std::size_t>(options.samples))
    throw std::runtime_error("dataset ended before the requested sample count");
  if (!options.allow_uninitialized && !vio.initialized()) throw std::runtime_error("OpenVINS did not initialize");
  const auto state = vio.get_state();
  if (!std::isfinite(state->_timestamp) || !state->_imu->pos().allFinite() || !state->_imu->vel().allFinite())
    throw std::runtime_error("non-finite final OpenVINS state");
  replay_profile::finish();
  const auto alg = vio_replay::summarize(vio_ms), cpu = vio_replay::summarize(cpu_ms);
  const auto dec = vio_replay::summarize(decode_ms);
  const auto interval = vio_replay::summarize(periods);
  const auto stage_rows = loadStageTimings(stage_timing, vio_ms.size());
  std::vector<double> frontend_ms, backend_ms, internal_ms, overhead_ms;
  std::vector<double> propagation_ms, msckf_ms, slam_update_ms, slam_delayed_ms, marginalization_ms;
  for (std::size_t index = 0; index < stage_rows.size(); ++index) {
    const auto &row = stage_rows[index];
    const double backend = row.propagation_ms + row.msckf_ms + row.slam_update_ms +
                           row.slam_delayed_ms + row.retriangulation_marginalization_ms;
    frontend_ms.push_back(dual ? tracking[index] : row.tracking_ms);
    backend_ms.push_back(backend);
    internal_ms.push_back(dual ? tracking[index] + backend : row.total_ms);
    overhead_ms.push_back(std::max(0.0, vio_ms[index] - internal_ms.back()));
    propagation_ms.push_back(row.propagation_ms);
    msckf_ms.push_back(row.msckf_ms);
    slam_update_ms.push_back(row.slam_update_ms);
    slam_delayed_ms.push_back(row.slam_delayed_ms);
    marginalization_ms.push_back(row.retriangulation_marginalization_ms);
  }
  const auto frontend = vio_replay::summarize(frontend_ms);
  const auto backend = vio_replay::summarize(backend_ms);
  const auto internal = vio_replay::summarize(internal_ms);
  const auto overhead = vio_replay::summarize(overhead_ms);
  const auto propagation = vio_replay::summarize(propagation_ms);
  const auto msckf = vio_replay::summarize(msckf_ms);
  const auto slam_update = vio_replay::summarize(slam_update_ms);
  const auto slam_delayed = vio_replay::summarize(slam_delayed_ms);
  const auto marginalization = vio_replay::summarize(marginalization_ms);
  const auto final_q = state->_imu->quat();
  const auto final_p = state->_imu->pos();
  const auto final_v = state->_imu->vel();
  const auto final_cov = ov_msckf::StateHelper::get_full_covariance(state);
  const double cov_min_diag = static_cast<double>(final_cov.diagonal().minCoeff());
  const double cov_asym_max = static_cast<double>((final_cov - final_cov.transpose()).cwiseAbs().maxCoeff());
  silencer.reset();
  std::cout << std::fixed << std::setprecision(3);
  if (options.json) {
    std::cout << std::setprecision(9);
    std::cout << "{\"benchmark\":\"openvins-full-replay\",\"initialization\":\""
              << (options.native_init ? "native" : "ground_truth_diagnostic")
              << "\",\"outlier_gate\":true,\"dynamic_imu_boundary\":true,\"backend_precision\":\"" << backend_precision()
              << "\",\"profile\":\"" << (options.stereo ? "stereo" : "mono")
              << "\",\"max_slam\":" << params.state_options.max_slam_features
              << ",\"chi2_tested\":" << ov_msckf::UpdaterMSCKF::replay_chi2_tested
              << ",\"chi2_rejected\":" << ov_msckf::UpdaterMSCKF::replay_chi2_rejected
              << ",\"active_retriangulation\":" << OPENVINS_ACTIVE_RETRIANGULATION
              << ",\"initialized\":" << (vio.initialized() ? "true" : "false") << ",\"frames\":" << processed
              << ",\"dual_core\":" << (dual ? "true" : "false")
              << ",\"output_interval_mean_ms\":" << interval.mean << ",\"output_interval_p95_ms\":" << interval.p95
              << ",\"samples\":" << vio_ms.size() << ",\"vio_mean_ms\":" << alg.mean << ",\"vio_p95_ms\":" << alg.p95
              << ",\"vio_p95_capacity_fps\":" << (1000.0 / (dual ? interval.p95 : alg.p95))
              << ",\"frontend_mean_ms\":" << frontend.mean << ",\"frontend_p95_ms\":" << frontend.p95
              << ",\"backend_mean_ms\":" << backend.mean << ",\"backend_p95_ms\":" << backend.p95
              << ",\"internal_mean_ms\":" << internal.mean << ",\"internal_p95_ms\":" << internal.p95
              << ",\"pipeline_overhead_mean_ms\":" << overhead.mean
              << ",\"pipeline_overhead_p95_ms\":" << overhead.p95
              << ",\"propagation_mean_ms\":" << propagation.mean
              << ",\"msckf_mean_ms\":" << msckf.mean
              << ",\"slam_update_mean_ms\":" << slam_update.mean
              << ",\"slam_delayed_mean_ms\":" << slam_delayed.mean
              << ",\"retriangulation_marginalization_mean_ms\":" << marginalization.mean
              << ",\"cpu_mean_ms\":" << cpu.mean << ",\"cpu_p95_ms\":" << cpu.p95
              << ",\"mean_cpu_parallelism\":" << (cpu.mean / (dual ? interval.mean : alg.mean))
              << ",\"decode_mean_ms\":" << dec.mean << ",\"state_timestamp\":" << state->_timestamp
              << ",\"final_quaternion_xyzw\":[" << final_q(0) << ',' << final_q(1) << ',' << final_q(2) << ',' << final_q(3) << ']'
              << ",\"final_position\":[" << final_p(0) << ',' << final_p(1) << ',' << final_p(2) << ']'
              << ",\"final_velocity\":[" << final_v(0) << ',' << final_v(1) << ',' << final_v(2) << ']'
              << ",\"covariance_min_diagonal\":" << cov_min_diag
              << ",\"covariance_asymmetry_max\":" << cov_asym_max << "}\n";
  } else {
    std::cout << "OpenVINS complete image+IMU replay\n  backend precision: " << backend_precision()
              << "\n  profile: " << (options.stereo ? "stereo" : "mono")
              << "\n  max SLAM features: " << params.state_options.max_slam_features
              << "\n  active-track re-triangulation: " << OPENVINS_ACTIVE_RETRIANGULATION
              << "\n  initialized: " << (vio.initialized() ? "yes" : "no") << "\n  frames/samples: " << processed << "/" << vio_ms.size()
              << "\n  output interval mean/p95: " << interval.mean << "/" << interval.p95 << " ms"
              << "\n  VIO mean/p50/p95/max: " << alg.mean << "/" << alg.p50 << "/" << alg.p95 << "/" << alg.maximum
              << " ms\n  frontend mean/p95: " << frontend.mean << "/" << frontend.p95
              << " ms\n  backend mean/p95: " << backend.mean << "/" << backend.p95
              << " ms\n  pipeline overhead mean/p95: " << overhead.mean << "/" << overhead.p95
              << " ms\n  p95 capacity: " << (1000.0 / (dual ? interval.p95 : alg.p95))
              << " fps\n  CPU mean/p95: " << cpu.mean << "/" << cpu.p95 << " ms"
              << "\n  mean CPU parallelism: " << (cpu.mean / (dual ? interval.mean : alg.mean))
              << "\n  image decode mean (excluded): " << dec.mean << " ms"
              << "\n  covariance min diagonal/asymmetry: " << cov_min_diag << '/' << cov_asym_max << "\n";
  }
  return 0;
} catch (const std::exception &error) {
  std::cerr << "error: " << error.what() << '\n';
  return 1;
}
