// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "mono-pipeline.h"
#include "ive-frontend.h"
#include "live-camera-wire.h"
#include "live-imu.h"
#include "replay-ros2.h"
#include "worker-io.h"

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <sys/time.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <zlib.h>

namespace {
volatile sig_atomic_t stopping = 0;

void stop(int) { stopping = 1; }

class LiveCamera {
public:
    explicit LiveCamera(const char *worker, bool ive = false)
    {
        int pair[2];
        if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair))
            throw std::runtime_error("Cannot create camera worker socket");
        int lk[2] = {-1, -1};
        if (ive) {
            const timeval timeout{5, 0};
            if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, lk) ||
                setsockopt(lk[0], SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
                setsockopt(lk[0], SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout))) {
                for (int fd : {pair[0], pair[1], lk[0], lk[1]})
                    if (fd >= 0) close(fd);
                throw std::runtime_error("Cannot create live IVE LK socket");
            }
        }
        pid_ = fork();
        if (!pid_) {
            // The estimator closes the socket so tide_cam can disable FSIN and close VI.
            signal(SIGINT, SIG_IGN);
            signal(SIGTERM, SIG_IGN);
            close(pair[0]);
            if (dup2(pair[1], STDIN_FILENO) < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
                _exit(126);
            close(pair[1]);
            if (ive) {
                close(lk[0]);
                if (dup2(lk[1], LIVE_IVE_FD) < 0)
                    _exit(126);
                close(lk[1]);
            }
            execl(worker, worker, ive ? "--ive" : nullptr, static_cast<char *>(nullptr));
            _exit(127);
        }
        close(pair[1]);
        if (ive)
            close(lk[1]);
        if (pid_ < 0) {
            if (ive)
                close(lk[0]);
            close(pair[0]);
            throw std::runtime_error("Cannot start the camera worker");
        }
        fd_ = pair[0];
        lk_fd_ = lk[0];
        tidesense_ive::set_live_socket(lk_fd_);
    }
    LiveCamera(const LiveCamera &) = delete;
    LiveCamera &operator=(const LiveCamera &) = delete;
    ~LiveCamera() { finish(); }

    bool read_frame(cv::Mat &image, live_camera_frame &frame)
    {
        if (worker_transfer(fd_, &frame, sizeof(frame), 0) != 1)
            return false;
        if (frame.width != static_cast<uint32_t>(image.cols) || frame.height != static_cast<uint32_t>(image.rows))
            throw std::runtime_error("OV9281 frame resolution differs from the calibration");
        return worker_transfer(fd_, image.data, image.total(), 0) == 1;
    }

    bool finish() noexcept
    {
        if (fd_ < 0)
            return true;
        if (lk_fd_ >= 0) {
            tidesense_ive::set_live_socket(-1);
            close(lk_fd_);
            lk_fd_ = -1;
        }
        close(fd_);
        fd_ = -1;
        int status = 0;
        pid_t waited;
        do {
            waited = waitpid(pid_, &status, 0);
        } while (waited < 0 && errno == EINTR);
        return waited == pid_ && WIFEXITED(status) && WEXITSTATUS(status) == 0;
    }

private:
    int fd_ = -1;
    int lk_fd_ = -1;
    pid_t pid_ = -1;
};

class FrameCompressor {
public:
    FrameCompressor()
    {
        if (deflateInit2(&stream_, Z_BEST_SPEED, Z_DEFLATED, MAX_WBITS, 8, Z_RLE) != Z_OK)
            throw std::runtime_error("Cannot initialize recording compression");
    }
    ~FrameCompressor() { deflateEnd(&stream_); }
    uint32_t size(std::vector<unsigned char> &source, std::vector<unsigned char> &out)
    {
        if (deflateReset(&stream_) != Z_OK)
            throw std::runtime_error("Cannot reset recording compression");
        stream_.next_in = source.data();
        stream_.avail_in = source.size();
        stream_.next_out = out.data();
        stream_.avail_out = out.size();
        if (deflate(&stream_, Z_FINISH) != Z_STREAM_END)
            throw std::runtime_error("Cannot compress calibration frame");
        return stream_.total_out;
    }
private:
    z_stream stream_{};
};

void record(const std::filesystem::path &folder, uint64_t seconds, const char *id, const char *worker)
{
    using std::filesystem::copy_file;
    if (!std::filesystem::create_directory(folder))
        throw std::runtime_error("Recording directory already exists");
    std::ofstream(folder / "INCOMPLETE") << "Capture in progress\n";
    std::ofstream(folder / "camera-config.yaml") << "recording_id: '" << id << "'\ncamera_count: 1\n";
    std::ofstream(folder / "imu-source.yaml") << "sensor: lsm6dso\nframe: imu_chip_xyz\nimu_value_domain: raw_si\n";
    if (const char *settings = std::getenv("OPENVINS_CAMERA_CONFIG"))
        if (*settings)
            copy_file(settings, folder / "camera.conf");

    std::ofstream images(folder / "frames.bin", std::ios::binary);
    std::ofstream measurements(folder / "imu.csv");
    images << "TIDESENSE_MON_V1\n";
    measurements << "#timestamp_ns,wx,wy,wz,ax,ay,az\n" << std::setprecision(17);
    uint64_t count = 0, imu_count = 0, first = 0, dropped = 0;
    live_camera_frame previous{};
    struct Header {
        uint32_t magic, version, width, height;
        uint64_t sequence, left, right;
        uint32_t left_ref, right_ref, fsin, reserved;
    };
    static_assert(sizeof(Header) == 56);
    cv::Mat image(LIVE_CAMERA_HEIGHT, LIVE_CAMERA_WIDTH, CV_8UC1);
    std::vector<unsigned char> record_bytes(sizeof(Header) + image.total());
    std::vector<unsigned char> compressed(record_bytes.size() * 2);
    FrameCompressor codec;
    {
        tide_cam_cv610::LiveImu imu;
        LiveCamera camera(worker);
        auto write_imu = [&](const ImuSample &sample) {
            measurements << sample.stamp_ns;
            for (double rate : sample.gyro)
                measurements << ',' << rate;
            for (double acceleration : sample.accel)
                measurements << ',' << acceleration;
            measurements << '\n';
            ++imu_count;
        };
        while (!stopping) {
            live_camera_frame frame{};
            if (!camera.read_frame(image, frame)) {
                if (stopping)
                    break;
                throw std::runtime_error("Camera closed during recording");
            }
            if (!imu.through(frame.timestamp_ns * 1e-9, write_imu))
                continue;
            if (!count)
                first = frame.timestamp_ns;
            if (count) {
                const uint32_t reference_step = frame.sensor_sequence - previous.sensor_sequence;
                if (frame.sequence <= previous.sequence || frame.timestamp_ns <= previous.timestamp_ns ||
                    frame.timestamp_ns - previous.timestamp_ns > 250000000 ||
                    !reference_step || reference_step % 2 || reference_step / 2 < frame.sequence - previous.sequence)
                    throw std::runtime_error("Camera timestamp or frame sequence discontinuity during recording");
                dropped += reference_step / 2 - 1;
            }
            const Header header{0x54444341, 1, frame.width, frame.height, frame.sequence,
                                frame.timestamp_ns, 0, frame.sensor_sequence, 0, 1, 0};
            std::memcpy(record_bytes.data(), &header, sizeof(header));
            auto *dest = record_bytes.data() + sizeof(header);
            for (int y = 0; y < image.rows; ++y) {
                const auto *row = image.ptr<unsigned char>(y);
                *dest++ = row[0];
                for (int x = 1; x < image.cols; ++x)
                    *dest++ = static_cast<unsigned char>(row[x] - row[x - 1]);
            }
            const auto size = codec.size(record_bytes, compressed);
            images.write(reinterpret_cast<const char *>(&size), sizeof(size));
            images.write(reinterpret_cast<const char *>(compressed.data()), size);
            if (!images || !measurements)
                throw std::runtime_error("Calibration recording write failed");
            previous = frame;
            ++count;
            auto elapsed = (frame.timestamp_ns - first) * 1e-9;
            if (count == 1 || count % 10 == 0) {
                std::ofstream(folder / "progress.tmp") << count << ' ' << elapsed << '\n';
                std::filesystem::rename(folder / "progress.tmp", folder / "progress");
            }
            if (seconds && elapsed >= seconds)
                break;
        }
        if (!camera.finish())
            throw std::runtime_error("Camera failed to close during recording");
    }
    images.close();
    measurements.close();
    if (!images || !measurements || count < 2)
        throw std::runtime_error("Calibration recording is incomplete");
    auto metadata = std::ofstream(folder / "metadata.yaml");
    metadata << "schema: tidesense-nano-dataset-v1\ncomplete: true\nwidth: " << LIVE_CAMERA_WIDTH
             << "\nheight: " << LIVE_CAMERA_HEIGHT << '\n'
             << "pairs: " << count << "\nimu_samples: " << imu_count << "\ndropped_frames: " << dropped << '\n';
    metadata.close();
    if (!metadata)
        throw std::runtime_error("Cannot save calibration recording metadata");
    std::ofstream(folder / "progress.tmp") << count << ' ' << (previous.timestamp_ns - first) * 1e-9 << '\n';
    std::filesystem::rename(folder / "progress.tmp", folder / "progress");
    std::filesystem::rename(folder / "INCOMPLETE", folder / "COMPLETE");
}
}

int main(int argc, char **argv) try
{
    const bool recording = argc == 6 && std::string(argv[1]) == "--record";
    if (argc != 5 && !recording)
        throw std::runtime_error("Usage: openvins_live CONFIG_DIR MAX_FRAMES POSES_CSV CAMERA_WORKER");
    std::size_t consumed = 0;
    const std::string limit = argv[recording ? 3 : 2];
    const auto max_frames = std::stoull(limit, &consumed);
    if (limit.front() == '-' || consumed != limit.size())
        throw std::runtime_error("MAX_FRAMES must be a nonnegative integer (0 means continuous)");
    struct sigaction action{};
    action.sa_handler = stop;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);

    if (recording) {
        const std::string id = argv[4];
        if (id.size() != 32 || id.find_first_not_of("0123456789abcdef") != std::string::npos)
            throw std::runtime_error("Invalid recording ID");
        record(argv[2], max_frames, argv[4], argv[5]);
        return 0;
    }

    ov_core::Printer::setPrintLevel("WARNING");
    const auto config = std::filesystem::path(argv[1]) / "estimator_config.yaml";
    auto parser = std::make_shared<ov_core::YamlParser>(config.string());
    ov_msckf::VioManagerOptions params;
    // Nano monocular defaults. Explicit fi_max_* entries still take precedence.
    params.featinit_options.max_cond_number = 40000;
    params.featinit_options.max_baseline = 80;
    params.print_and_load(parser);
    if (!parser->successful() || params.state_options.num_cameras != 1)
        throw std::runtime_error("Live input requires a complete single-camera Nano calibration");
    std::vector<int> size;
    parser->parse_external("relative_config_imucam", "cam0", "resolution", size);
    if (size != std::vector<int>{LIVE_CAMERA_WIDTH, LIVE_CAMERA_HEIGHT} || params.downsample_cameras)
        throw std::runtime_error("Live input requires native 640x400 OV9281 calibration and downsample_cameras: false");
    params.use_stereo = false;
    params.use_klt = true;
    params.num_opencv_threads = 1;
    params.use_multi_threading_pubs = false;
    params.use_multi_threading_subs = false;
    params.use_aruco = false;
    ov_msckf::VioManager vio(params);
    const cv::Mat mask = params.use_mask ? params.masks.at(0) : cv::Mat::zeros(size[1], size[0], CV_8UC1);

    std::ofstream poses(argv[3]);
    if (!poses)
        throw std::runtime_error("Cannot open live pose CSV");
    poses << "#timestamp_ns,px,py,pz,qx,qy,qz,qw\n" << std::setprecision(17);
    tidesense_openvins::ReplayRos2 ros2;
    tide_cam_cv610::LiveImu imu;
    const char *lk = std::getenv("OPENVINS_LIVE_LK");
    if (lk && std::strcmp(lk, "ive") && std::strcmp(lk, "cpu"))
        throw std::runtime_error("OPENVINS_LIVE_LK must be ive or cpu");
    const bool use_ive = !lk || std::strcmp(lk, "cpu");
    const char *prediction = std::getenv("OPENVINS_GYRO_PREDICTION");
    const bool use_gyro = !prediction || !std::strcmp(prediction, "1");
    if (!use_gyro && std::strcmp(prediction, "0"))
        throw std::runtime_error("OPENVINS_GYRO_PREDICTION must be 0 or 1");
    tidesense_openvins::GyroFlow flow(params.gravity_mag);
    LiveCamera camera(argv[4], use_ive);
    std::cerr << "Live OpenVINS LK: " << (use_ive ? "IVE" : "CPU") << '\n';

    using Clock = std::chrono::steady_clock;
    uint64_t frames = 0, fused = 0, tracked = 0, dropped = 0;
    uint64_t first_stamp = 0, last_stamp = 0, last_sequence = 0;
    double total_ms = 0;
    auto output = [&](uint64_t stamp, double timestamp, Clock::time_point begin, Clock::time_point end) {
        total_ms += std::chrono::duration<double, std::milli>(end - begin).count();
        ++fused;
        ros2.submit(vio, stamp, timestamp);
        const auto state = vio.get_state();
        if (vio.initialized() && std::abs(state->_timestamp - timestamp) < 1e-6) {
            const Eigen::Vector3d p = state->_imu->pos().cast<double>();
            const Eigen::Quaterniond q = Eigen::Quaterniond(state->_imu->Rot().cast<double>().transpose()).normalized();
            if (!p.allFinite() || !q.coeffs().allFinite())
                throw std::runtime_error("OpenVINS produced a non-finite live pose");
            ++tracked;
            poses << stamp << ',' << p.x() << ',' << p.y() << ',' << p.z()
                  << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << '\n';
            if (!poses)
                throw std::runtime_error("Cannot write live pose CSV");
        }
    };
    using Pipeline = tidesense_openvins::MonoPipeline;
    std::unique_ptr<Pipeline> pipeline;
    if (Pipeline::requested()) {
        pipeline = std::make_unique<Pipeline>(vio, params, &flow, use_gyro, [&](const Pipeline::Frame &result) {
            output(result.stamp, result.camera.timestamp, result.start, result.end);
        });
    }
    while (!stopping && (!max_frames || frames < max_frames)) {
        // The KLT tracker retains a shallow copy of each frame it uses.
        cv::Mat image(size[1], size[0], CV_8UC1);
        live_camera_frame frame{};
        if (!camera.read_frame(image, frame)) {
            if (stopping)
                break;
            throw std::runtime_error("Camera worker closed the frame stream; check the board log");
        }
        if (stopping)
            break;
        if (frame.timestamp_ns <= last_stamp || frame.sequence <= last_sequence)
            throw std::runtime_error("Camera timestamps or sequence moved backwards");
        dropped += frame.sequence - last_sequence - 1;
        last_sequence = frame.sequence;
        last_stamp = frame.timestamp_ns;
        if (!frames++)
            first_stamp = frame.timestamp_ns;

        const double timestamp = frame.timestamp_ns * 1e-9;
        const double target = pipeline ? pipeline->target(timestamp) : timestamp + vio.get_state()->_calib_dt_CAMtoIMU->value()(0);
        if (!std::isfinite(target))
            throw std::runtime_error("Invalid camera to IMU time offset");
        if (!imu.through(target, [&](const ImuSample &raw) {
                ov_core::ImuData sample;
                sample.timestamp = raw.stamp_ns * 1e-9;
                sample.wm = Eigen::Map<const Eigen::Vector3d>(raw.gyro.data());
                sample.am = Eigen::Map<const Eigen::Vector3d>(raw.accel.data());
                if (pipeline) {
                    pipeline->push(sample);
                } else {
                    if (use_gyro) flow.push(sample);
                    vio.feed_measurement_imu(sample);
                }
            }))
            continue; // The camera preceded the start of the paired IMU stream.
        const auto begin = Clock::now();
        ov_core::CameraData data;
        data.timestamp = timestamp;
        data.sensor_ids = {0};
        data.images = {image};
        data.masks = {mask};
        if (pipeline) {
            pipeline->submit(frame.timestamp_ns, data, begin);
        } else {
            flow.prepare(target, *vio.get_state(), use_gyro && vio.initialized_time() >= 0);
            vio.feed_measurement_camera(data);
            output(frame.timestamp_ns, timestamp, begin, Clock::now());
        }
    }
    if (pipeline) pipeline->drain();
    if (!camera.finish())
        throw std::runtime_error("Camera worker failed during shutdown; check the board log");
    std::cout << "frames=" << frames << " imu_fused=" << fused << " poses=" << tracked << " dropped=" << dropped
              << " gyro_predictions=" << flow.predicted_frames() << " camera_hz=" << (last_stamp > first_stamp ? (frames - 1) * 1e9 / (last_stamp - first_stamp) : 0)
              << " vio_mean_ms=" << (fused ? total_ms / fused : 0);
    imu.report();
    std::cout << std::endl;
    return 0;
} catch (const std::exception &error) {
    std::cerr << "Live OpenVINS: " << error.what() << '\n';
    return 1;
}
