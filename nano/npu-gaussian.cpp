// SPDX-License-Identifier: GPL-3.0-or-later
#include "npu-gaussian.h"
#include "npu-gaussian-wire.h"
#include "worker-io.h"

#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

thread_local bool in_descriptor = false;

class DescriptorScope {
public:
    DescriptorScope() : previous_(in_descriptor) { in_descriptor = true; }
    ~DescriptorScope() { in_descriptor = previous_; }

private:
    bool previous_;
};

class Worker {
public:
    Worker(const char *program, const char *model)
        : input_(NPU_GAUSSIAN_INPUT_WIDTH * NPU_GAUSSIAN_INPUT_HEIGHT),
          output_(NPU_GAUSSIAN_WIDTH * NPU_GAUSSIAN_HEIGHT)
    {
        int pair[2];
        if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair))
            throw std::runtime_error("Cannot open NPU Gaussian worker socket");
        const timeval timeout{10, 0};
        if (setsockopt(pair[0], SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
            setsockopt(pair[0], SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout))) {
            close(pair[0]);
            close(pair[1]);
            throw std::runtime_error("Cannot set NPU Gaussian worker socket timeout");
        }
        pid_ = fork();
        if (pid_ == 0) {
            close(pair[0]);
            if (dup2(pair[1], STDIN_FILENO) < 0)
                _exit(126);
            close(pair[1]);
            execl(program, program, model, static_cast<char *>(nullptr));
            _exit(127);
        }
        close(pair[1]);
        if (pid_ < 0) {
            close(pair[0]);
            throw std::runtime_error("Cannot start NPU Gaussian worker");
        }
        fd_ = pair[0];
    }

    ~Worker()
    {
        close(fd_);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    }

    void blur(cv::Mat &image)
    {
        if (image.cols != NPU_GAUSSIAN_WIDTH || image.rows != NPU_GAUSSIAN_HEIGHT || image.type() != CV_8UC1)
            throw std::runtime_error("The NPU Gaussian model expects 640x480 grayscale images");

        // ORB has already reflected the border in the parent pyramid image.
        cv::Mat padded = image;
        padded.adjustROI(NPU_GAUSSIAN_PADDING, NPU_GAUSSIAN_PADDING, NPU_GAUSSIAN_PADDING, NPU_GAUSSIAN_PADDING);
        if (padded.cols != NPU_GAUSSIAN_INPUT_WIDTH || padded.rows != NPU_GAUSSIAN_INPUT_HEIGHT)
            throw std::runtime_error("The ORB pyramid has insufficient Gaussian padding");

        std::lock_guard<std::mutex> guard(lock_);
        for (int y = 0; y < padded.rows; ++y)
            std::memcpy(input_.data() + y * padded.cols, padded.ptr(y), padded.cols);
        if (worker_transfer(fd_, input_.data(), input_.size(), 1) != 1 ||
            worker_transfer(fd_, output_.data(), output_.size(), 0) != 1)
            throw std::runtime_error("NPU Gaussian worker failed to return an image");
        for (int y = 0; y < image.rows; ++y)
            std::memcpy(image.ptr(y), output_.data() + y * image.cols, image.cols);
    }

private:
    int fd_ = -1;
    pid_t pid_ = -1;
    std::mutex lock_;
    std::vector<unsigned char> input_;
    std::vector<unsigned char> output_;
};

}

namespace tidesense_gaussian {

void compute(cv::Feature2D &orb, const cv::Mat &image, std::vector<cv::KeyPoint> &points, cv::Mat &descriptors)
{
    DescriptorScope scope;
    orb.compute(image, points, descriptors);
}

}

// These labels match cv::GaussianBlur in the pinned static OpenCV ARMv7 build.
#define GAUSSIAN_BLUR_SYMBOL "_ZN2cv12GaussianBlurERKNS_11_InputArrayERKNS_12_OutputArrayENS_5Size_IiEEddi"

void real_gaussian_blur(cv::InputArray, cv::OutputArray, cv::Size, double, double, int)
    asm("__real_" GAUSSIAN_BLUR_SYMBOL);
void wrapped_gaussian_blur(cv::InputArray, cv::OutputArray, cv::Size, double, double, int)
    asm("__wrap_" GAUSSIAN_BLUR_SYMBOL);

void wrapped_gaussian_blur(cv::InputArray input, cv::OutputArray output, cv::Size kernel,
                           double sigma_x, double sigma_y, int border)
{
    const char *program = std::getenv("OPENVINS_GAUSSIAN_WORKER");
    if (in_descriptor && program && kernel == cv::Size(7, 7) && sigma_x == 2.0 && sigma_y == 2.0 &&
        border == cv::BORDER_REFLECT_101) {
        const char *model = std::getenv("OPENVINS_GAUSSIAN_MODEL");
        if (!model)
            throw std::runtime_error("OPENVINS_GAUSSIAN_MODEL is required for the NPU");
        cv::Mat image = input.getMat();
        cv::Mat destination = output.getMat();
        if (image.data != destination.data || image.size() != destination.size())
            throw std::runtime_error("The ORB Gaussian filter must operate in place");
        static Worker worker(program, model);
        worker.blur(image);
        return;
    }
    real_gaussian_blur(input, output, kernel, sigma_x, sigma_y, border);
}
