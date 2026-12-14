// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Core>

namespace ov_msckf {
namespace filter {

// Only the propagation and update matrices change precision. Timestamps,
// camera models, nominal state objects and initialization retain their types.
#ifdef OPENVINS_FP32_BACKEND
using Scalar = float;
#else
using Scalar = double;
#endif
using MatrixX = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>;
using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;
using Matrix4 = Eigen::Matrix<Scalar, 4, 4>;
using VectorX = Eigen::Matrix<Scalar, Eigen::Dynamic, 1>;
using Vector2 = Eigen::Matrix<Scalar, 2, 1>;
using Vector3 = Eigen::Matrix<Scalar, 3, 1>;
using Vector4 = Eigen::Matrix<Scalar, 4, 1>;

} // namespace filter
} // namespace ov_msckf
