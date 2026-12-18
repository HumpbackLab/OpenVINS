// SPDX-License-Identifier: GPL-3.0-or-later
// Build with g++ -std=c++17 -I/usr/include/eigen3 tests/msckf-policy.cpp
#include "../msckf-policy.h"
#include <cassert>
#include <cstdlib>
#include <map>
#include <vector>

struct Variable {
    int index;
    int id() const { return index; }
    int size() const { return 3; }
};

struct Imu {
    Variable position{0}, velocity{3};
    Variable *p() { return &position; }
    Variable *v() { return &velocity; }
};

struct State {
    Imu *_imu;
};

struct Feature {
    std::map<int, std::vector<double>> timestamps{{0, {0, 1}}};
    std::map<int, std::vector<Eigen::Vector2f>> uvs_norm{{0, {Eigen::Vector2f::Zero()}}};
    Eigen::Vector3d p_FinG{0, 0, 5};
};

struct Pose {
    Eigen::Vector3d _pos;
};

int main()
{
    using namespace nano_ekf;
    // Test the default launch and never truncate an inherited diagnostic file.
    unsetenv("OPENVINS_EKF_CSV");
    unsetenv("OPENVINS_MSCKF_HUBER");
    unsetenv("OPENVINS_MSCKF_GUARD");
    unsetenv("OPENVINS_MSCKF_STAGGER");
    assert(!options().csv.is_open() && !options().huber && !options().guard && options().stagger);
    setenv("OPENVINS_MSCKF_STAGGER", "0", 1);
    assert(!Options{}.stagger);
    setenv("OPENVINS_MSCKF_STAGGER", "1", 1);
    assert(Options{}.stagger);
    unsetenv("OPENVINS_MSCKF_STAGGER");

    options().guard = true;
    options().huber = true;
    frame.msckf = true;
    Feature feature;
    std::map<int, std::map<int, Pose>> cameras{{0, {{0, {{0, 0, 0}}}, {1, {{0.01, 0, 0}}}}}};
    Eigen::MatrixXf h = Eigen::MatrixXf::Ones(2, 3);
    Eigen::VectorXf r = Eigen::VectorXf::Constant(2, 6);
    auto &visual = frame.visual;
    visual.accept(feature, cameras, 1, h, r);
    assert(visual.parallax_ok == 0 && visual.weak());
    assert(visual.downweighted == 1 && h.isConstant(0.5f) && r.isConstant(3.f));

    Imu imu;
    State state{&imu};
    std::vector<Variable *> order{imu.p()};
    Eigen::MatrixXf cov = Eigen::MatrixXf::Identity(6, 6);
    const Eigen::MatrixXf original = cov;
    auto trial = [&](float dp, float dv, float expected_scale) {
        visual.gain_scale = 1;
        cov = original;
        Correction correction(cov);
        cov *= 0.5f;
        Eigen::VectorXf dx = Eigen::VectorXf::Zero(6);
        dx(0) = dp;
        dx(3) = dv;
        correction.adjust(&state, cov, order, h, r, dx);
        assert(std::abs(visual.gain_scale - expected_scale) < 1e-6);
        assert(std::abs(dx(0) - dp * expected_scale) < 1e-6);
        assert(std::abs(dx(3) - dv * expected_scale) < 1e-6);
        // For P=R=I and H=I the nominal gain is 1/2.
        const float k = expected_scale / 2;
        assert(cov.isApprox(original * ((1-k)*(1-k) + k*k)));
    };
    trial(0.04f, 0, 1);
    trial(0.10f, 0, 0.5f);
    trial(0.04f, 0.50f, 0.5f);
    frame.msckf = false; // A following non-visual update must still work.
    trial(0.10f, 0.50f, 1);
    frame.msckf = true;

    cameras.at(0).at(1)._pos.x() = 0.2;
    r.setConstant(0.5f);
    for (int i = 0; i < 5; ++i)
        visual.accept(feature, cameras, 1, h, r);
    assert(r.isConstant(0.5f) && visual.parallax_ok == 5);
    assert(visual.weak()); // All final observations in one image location.
    trial(0.10f, 0, 0.5f);
    feature.uvs_norm.at(0).back().x() = 0.5f;
    visual.accept(feature, cameras, 1, h, r);
    assert(!visual.weak());
    trial(0.06f, 0, 1);
    options().guard = false;
    options().huber = false;
    visual = Visual{};
    r.setConstant(6.f);
    visual.accept(feature, cameras, 1, h, r);
    assert(r.isConstant(6.f) && visual.downweighted == 0);
    trial(0.06f, 0.30f, 1);
}
