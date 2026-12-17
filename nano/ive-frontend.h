// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_IVE_FRONTEND_H
#define TIDESENSE_IVE_FRONTEND_H

#include <opencv2/video/tracking.hpp>

namespace tidesense_ive {

// The live camera owns this connected socket. Pass -1 after the last frame.
void set_live_socket(int fd) noexcept;
bool enabled() noexcept;
void pyramid(const cv::Mat &image, std::vector<cv::Mat> &output, cv::Size window, int levels);
void track(const std::vector<cv::Mat> &previous, const std::vector<cv::Mat> &current,
           const std::vector<cv::Point2f> &points, std::vector<cv::Point2f> &next,
           std::vector<unsigned char> &status, std::vector<float> &error,
           cv::Size window, int levels, cv::TermCriteria criteria, int flags,
           const std::vector<unsigned char> &shallow = {});

}

#endif
