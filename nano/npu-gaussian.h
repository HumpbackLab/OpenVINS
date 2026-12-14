// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <opencv2/features2d.hpp>

namespace tidesense_gaussian {

void compute(cv::Feature2D &orb, const cv::Mat &image, std::vector<cv::KeyPoint> &points, cv::Mat &descriptors);

}
