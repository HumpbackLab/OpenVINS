// SPDX-License-Identifier: GPL-3.0-or-later
// Nano FP32/mixed backend. Long-track staggering is enabled by default.
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>

namespace nano_ekf {

inline bool enabled(const char *name, bool fallback = false)
{
    const char *value = std::getenv(name);
    if (!value) return fallback;
    if (!std::strcmp(value, "0")) return false;
    if (!std::strcmp(value, "1")) return true;
    throw std::invalid_argument(std::string(name) + " must be 0 or 1");
}

struct Options {
    bool huber = enabled("OPENVINS_MSCKF_HUBER");
    bool guard = enabled("OPENVINS_MSCKF_GUARD");
    bool stagger = enabled("OPENVINS_MSCKF_STAGGER", true);
    std::ofstream csv;

    Options()
    {
        const char *path = std::getenv("OPENVINS_EKF_CSV");
        if (!path || !*path) return;
        csv.open(path);
        if (!csv) throw std::runtime_error("Cannot open OPENVINS_EKF_CSV");
        csv << "timestamp_ns,kind,tracked,candidates,triangulated,accepted,downweighted,"
               "parallax_ok,spread_norm,weak,gain_scale,projected_rms_px,peak_track_rms_px,"
               "rows,res_before,res_after,proposed_dp_m,proposed_dv_mps,"
               "pre_px,pre_py,pre_pz,pre_vx,pre_vy,pre_vz,post_px,post_py,post_pz,post_vx,post_vy,post_vz,"
               "lost,marginal,full_length,early,over_limit,over_limit_multi\n"
            << std::setprecision(12);
    }
};

// The Nano backend handles frames in order. A frame can have zero or multiple
// corrections. Keep the guard scoped strictly to the MSCKF call.
inline Options &options()
{
    static Options opts;
    return opts;
}

struct Visual {
    size_t lost = 0, marginal = 0, full_length = 0, early = 0, over_limit = 0, over_limit_multi = 0;
    int candidates = 0, triangulated = 0, accepted = 0, downweighted = 0, parallax_ok = 0;
    double sum_sq = 0, peak = 0, spread = 0;
    int rows = 0;
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    double scatter = 0;
    float gain_scale = 1;

    bool weak() const { return accepted <= 5 || parallax_ok < 3 || spread < 0.08; }

    // One robust weight per track, invariant to the chosen nullspace basis.
    // Apply it only after the original chi-square gate, before QR compression.
    template<class Feature, class Cameras>
    void accept(const Feature &feature, const Cameras &cameras, float sigma,
                Eigen::MatrixXf &h, Eigen::VectorXf &res)
    {
        if (!res.size()) return;
        const double sq = res.squaredNorm();
        const double rms = std::sqrt(sq / res.size());
        ++accepted;
        sum_sq += sq;
        rows += res.size();
        peak = std::max(peak, rms);
        const double cutoff = 1.5 * sigma;
        if (options().huber && rms > cutoff) {
            const float scale = std::sqrt(cutoff / rms);
            res *= scale;
            h *= scale;
            ++downweighted;
        }
        if (!options().guard && !options().csv.is_open()) return;

        // Count tracks with at least one degree of triangulation angle
        // relative to their first sighting. Global rays exclude pure rotation.
        const auto &obs = *feature.timestamps.begin();
        const auto &poses = cameras.at(obs.first);
        const Eigen::Vector3d first = feature.p_FinG - poses.at(obs.second.front())._pos;
        for (double t : obs.second) {
            const Eigen::Vector3d ray = feature.p_FinG - poses.at(t)._pos;
            const double dot = first.dot(ray);
            constexpr double cos_squared_one_degree = 0.999695414;
            if (dot > 0 && dot * dot < cos_squared_one_degree * first.squaredNorm() * ray.squaredNorm()) {
                ++parallax_ok;
                break;
            }
        }
        const Eigen::Vector2d uv = feature.uvs_norm.at(obs.first).back().template head<2>().template cast<double>();
        const Eigen::Vector2d diff = uv - mean;
        mean += diff / accepted;
        scatter += diff.dot(uv - mean);
        spread = std::sqrt(std::max(0.0, scatter / accepted));
    }
};

struct Frame {
    long long stamp = 0;
    int tracked = 0;
    bool msckf = false, zupt = false, logged = false;
    Visual visual;
};
inline thread_local Frame frame;

struct Estimate {
    Eigen::Vector3d p, v;
    template<class State>
    explicit Estimate(const State &s) : p(s->_imu->pos()), v(s->_imu->vel()) {}
};

inline void write(const char *kind, const Estimate &pre, const Estimate &post, int rows = 0,
                  double before = 0, double after = 0, double dp = 0, double dv = 0)
{
    auto &out = options().csv;
    const Visual empty;
    const Visual &v = frame.msckf || !std::strcmp(kind, "none") ? frame.visual : empty;
    out << frame.stamp << ',' << kind << ',' << frame.tracked << ',' << v.candidates << ','
        << v.triangulated << ',' << v.accepted << ',' << v.downweighted << ',' << v.parallax_ok << ','
        << v.spread << ',' << (frame.msckf && v.weak()) << ',' << v.gain_scale << ','
        << (v.rows ? std::sqrt(v.sum_sq / v.rows) : 0) << ',' << v.peak << ','
        << rows << ',' << before << ',' << after << ',' << dp << ',' << dv;
    for (const auto &vec : {pre.p, pre.v, post.p, post.v})
        for (int i = 0; i < 3; ++i) out << ',' << vec(i);
    out << ',' << v.lost << ',' << v.marginal << ',' << v.full_length << ',' << v.early
        << ',' << v.over_limit << ',' << v.over_limit_multi << '\n';
    if (!out) throw std::runtime_error("Cannot write OPENVINS_EKF_CSV");
    frame.logged = true;
}

template<class State>
struct CameraFrame {
    const State &state;
    CameraFrame(const State &s, double timestamp) : state(s)
    {
        frame = Frame{};
        frame.stamp = std::llround(timestamp * 1e9);
    }
    ~CameraFrame() noexcept(false)
    {
        if (!std::uncaught_exceptions() && options().csv.is_open() && !frame.logged) {
            const Estimate current(state);
            write("none", current, current);
        }
    }
};

// Only save a prior for batches that could need a reduced gain. No change
// to the nominal Kalman update for ZUPT, strong observations or small steps.
struct Correction {
    Eigen::MatrixXf prior;
    double dp = 0, dv = 0, before = 0, after = 0;
    int rows = 0;

    explicit Correction(const Eigen::MatrixXf &cov)
    {
        if (frame.msckf && options().guard && frame.visual.weak()) prior = cov;
    }

    template<class State, class Order>
    void adjust(const State &s, Eigen::MatrixXf &cov, const Order &order,
               const Eigen::MatrixXf &h, const Eigen::VectorXf &r, Eigen::VectorXf &dx)
    {
        if (!prior.size() && !options().csv.is_open()) return;
        dp = dx.segment<3>(s->_imu->p()->id()).norm();
        dv = dx.segment<3>(s->_imu->v()->id()).norm();
        if (prior.size()) {
            const float scale = 1.0 / std::max({1.0, dp / 0.05, dv / 0.25});
            if (scale < 1) {
                // For a scaled Kalman gain a*K the Joseph update is
                // P_prior - a*(2-a)*K*S*K'. Blend the two covariances
                // including all cross terms, and scale the entire increment.
                const float retained = (1 - scale) * (1 - scale);
                cov = retained * prior + (1 - retained) * cov;
                dx *= scale;
                frame.visual.gain_scale = scale;
            }
        }
        if (options().csv.is_open()) {
            rows = r.size();
            before = r.norm();
            Eigen::VectorXf residual = r;
            int col = 0;
            for (const auto &var : order) {
                residual.noalias() -= h.middleCols(col, var->size()) * dx.segment(var->id(), var->size());
                col += var->size();
            }
            after = residual.norm();
        }
    }
};
} // namespace nano_ekf
