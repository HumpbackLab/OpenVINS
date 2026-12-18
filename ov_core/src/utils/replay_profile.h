#pragma once
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
namespace replay_profile {
using Clock = std::chrono::steady_clock;
enum Stage { Histogram, Pyramid, Detection, Flow, Normalize, Ransac, TrackOther,
             Clean, Triangulate, System, Compress, Ekf, Matching, Count };
inline thread_local std::array<double, Count> elapsed{};
inline bool enabled = false;
inline FILE *output = nullptr;
inline void init() {
  const char *path = std::getenv("OPENVINS_DETAIL_CSV");
  if (!path) return;
  output = std::fopen(path, "w");
  if (!output) { std::perror(path); std::exit(2); }
  enabled = true;
  std::fprintf(output, "timestamp_ns,initialized,measured,decode_ms,vio_ms,cpu_ms,start_ns,end_ns,histogram_ms,pyramid_ms,detection_ms,flow_ms,normalize_ms,ransac_ms,track_other_ms,msckf_clean_ms,msckf_triangulate_ms,msckf_system_ms,msckf_compress_ms,msckf_ekf_ms,matching_total_ms\n");
}
struct Chain {
  Stage stage;
  Clock::time_point last;
  explicit Chain(Stage value) : stage(value), last(enabled ? Clock::now() : Clock::time_point{}) {}
  void next(Stage value) {
    if (enabled) {
      auto now = Clock::now();
      elapsed[stage] += std::chrono::duration<double, std::milli>(now-last).count();
      last = now;
    }
    stage = value;
  }
  ~Chain() { next(stage); }
};
inline void write(long long ts, bool initialized, bool measured, double decode, double vio, double cpu,
                  Clock::time_point start, Clock::time_point end) {
  if (!enabled) return;
  std::fprintf(output, "%lld,%d,%d,%.9f,%.9f,%.9f,%lld,%lld", ts, initialized, measured, decode, vio, cpu,
      (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count(),
      (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(end.time_since_epoch()).count());
  for (double value : elapsed) std::fprintf(output, ",%.9f", value);
  std::fputc('\n', output);
}
inline void finish() { if (output) { std::fclose(output); output = nullptr; } }
}
