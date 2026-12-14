// Factor and update the EKF covariance in double precision while retaining
// the ARM32 OpenVINS binary's float covariance storage and Jacobians.
#pragma once

#include <Eigen/Dense>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace tidesense_openvins {

inline bool mixed_covariance()
{
    const char *mode = std::getenv("OPENVINS_MIXED_COVARIANCE");
    return mode && std::strcmp(mode, "1") == 0;
}

inline Eigen::MatrixXf narrow_covariance(const Eigen::MatrixXd &covariance)
{
    if (!covariance.allFinite() || (covariance.diagonal().array() <= 0.0).any())
        throw std::runtime_error("Mixed EKF produced an invalid covariance");

    const Eigen::VectorXd scale = covariance.diagonal().cwiseSqrt();
    Eigen::VectorXd roundoff = Eigen::VectorXd::Zero(scale.size());
    Eigen::MatrixXf result(scale.size(), scale.size());
    // Bound the symmetric rounding error in diagonal-normalized coordinates.
    // Adding its absolute row sum to the diagonal makes the cast's net error
    // positive semidefinite, including for freshly cloned, dependent states.
    for (Eigen::Index col = 0; col < scale.size(); ++col) {
        for (Eigen::Index row = 0; row < col; ++row) {
            const double entry = covariance(row, col);
            const float rounded = static_cast<float>(entry);
            const double error = std::abs(rounded - entry);
            if (error != 0.0) {
                const double normalized = error / (scale(row) * scale(col));
                roundoff(row) += normalized;
                roundoff(col) += normalized;
            }
            result(row, col) = result(col, row) = rounded;
        }
    }
    for (Eigen::Index i = 0; i < scale.size(); ++i) {
        const double bound = covariance(i, i) * (1.0 + roundoff(i));
        float diagonal = static_cast<float>(bound);
        if (diagonal < bound)
            diagonal = std::nextafter(diagonal, std::numeric_limits<float>::infinity());
        result(i, i) = diagonal;
    }
    if (!result.allFinite())
        throw std::runtime_error("Mixed EKF covariance exceeds FP32 range");
    return result;
}

template <typename Variables>
void propagate_covariance(Eigen::MatrixXf &covariance, const Variables &old_order,
                          const Eigen::MatrixXf &transition, const Eigen::MatrixXf &noise,
                          int start)
{
    const Eigen::MatrixXd phi = transition.cast<double>();
    Eigen::MatrixXd cross = Eigen::MatrixXd::Zero(covariance.rows(), phi.rows());
    Eigen::Index column = 0;
    for (const auto &var : old_order) {
        cross.noalias() += covariance.middleCols(var->id(), var->size()).template cast<double>()
                           * phi.middleCols(column, var->size()).transpose();
        column += var->size();
    }
    Eigen::MatrixXd propagated = noise.cast<double>();
    column = 0;
    for (const auto &var : old_order) {
        propagated.noalias() += phi.middleCols(column, var->size())
                                * cross.middleRows(var->id(), var->size());
        column += var->size();
    }
    Eigen::MatrixXd next = covariance.cast<double>();
    next.middleCols(start, phi.rows()) = cross;
    next.middleRows(start, phi.rows()) = cross.transpose();
    next.block(start, start, phi.rows(), phi.rows()) = propagated;
    covariance = narrow_covariance(next);
}

template <typename Variables>
Eigen::VectorXf update_covariance(Eigen::MatrixXf &covariance, const Variables &order,
                                  const Eigen::MatrixXf &jacobian, const Eigen::VectorXf &residual,
                                  const Eigen::MatrixXf &noise)
{
    const Eigen::MatrixXd h = jacobian.cast<double>();
    Eigen::MatrixXd selected(covariance.rows(), h.cols());
    Eigen::Index column = 0;
    for (const auto &var : order) {
        selected.middleCols(column, var->size()) =
            covariance.middleCols(var->id(), var->size()).template cast<double>();
        column += var->size();
    }
    const Eigen::MatrixXd cross = selected * h.transpose();
    Eigen::MatrixXd measured(h.cols(), h.rows());
    Eigen::Index row = 0;
    for (const auto &var : order) {
        measured.middleRows(row, var->size()) = cross.middleRows(var->id(), var->size());
        row += var->size();
    }
    const Eigen::MatrixXd innovation = h * measured + noise.cast<double>();
    const Eigen::LLT<Eigen::MatrixXd, Eigen::Upper> factor(innovation);
    if (factor.info() != Eigen::Success)
        throw std::runtime_error("Mixed EKF innovation covariance is not positive definite");
    const Eigen::MatrixXd gain = factor.solve(cross.transpose()).transpose();
    Eigen::MatrixXd next = covariance.cast<double>();
    next.triangularView<Eigen::Upper>() -= gain * cross.transpose();
    const Eigen::VectorXf delta = (gain * residual.cast<double>()).cast<float>();
    if (!delta.allFinite())
        throw std::runtime_error("Mixed EKF produced an invalid state increment");
    covariance = narrow_covariance(next);
    return delta;
}

} // namespace tidesense_openvins
