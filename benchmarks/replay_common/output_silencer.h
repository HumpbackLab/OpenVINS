#pragma once

#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <streambuf>

#include <fcntl.h>
#include <unistd.h>

namespace vio_replay {

class NullBuffer : public std::streambuf {
 protected:
  int overflow(int character) override { return traits_type::not_eof(character); }
};

class OutputSilencer {
 public:
  OutputSilencer()
      : old_out_(std::cout.rdbuf(&null_)), old_err_(std::cerr.rdbuf(&null_)) {
    std::fflush(stdout);
    std::fflush(stderr);
    saved_out_ = dup(STDOUT_FILENO);
    saved_err_ = dup(STDERR_FILENO);
    const int null_fd = open("/dev/null", O_WRONLY);
    if (saved_out_ < 0 || saved_err_ < 0 || null_fd < 0 ||
        dup2(null_fd, STDOUT_FILENO) < 0 || dup2(null_fd, STDERR_FILENO) < 0) {
      if (null_fd >= 0) close(null_fd);
      restore();
      throw std::runtime_error("failed to silence upstream logging");
    }
    close(null_fd);
  }
  ~OutputSilencer() { restore(); }
  OutputSilencer(const OutputSilencer &) = delete;
  OutputSilencer &operator=(const OutputSilencer &) = delete;

  void restore() {
    std::fflush(stdout);
    std::fflush(stderr);
    if (saved_out_ >= 0) { dup2(saved_out_, STDOUT_FILENO); close(saved_out_); saved_out_ = -1; }
    if (saved_err_ >= 0) { dup2(saved_err_, STDERR_FILENO); close(saved_err_); saved_err_ = -1; }
    if (old_out_) { std::cout.rdbuf(old_out_); old_out_ = nullptr; }
    if (old_err_) { std::cerr.rdbuf(old_err_); old_err_ = nullptr; }
  }

 private:
  NullBuffer null_;
  std::streambuf *old_out_ = nullptr;
  std::streambuf *old_err_ = nullptr;
  int saved_out_ = -1;
  int saved_err_ = -1;
};

}  // namespace vio_replay
