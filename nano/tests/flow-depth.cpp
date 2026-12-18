// SPDX-License-Identifier: GPL-3.0-or-later
#include "../gyro-flow.h"

#include <array>
#include <cassert>

using namespace tidesense_openvins;
using V = Eigen::Vector3f;
using D = Eigen::Vector3d;
using M = Eigen::Matrix3d;

// Minimal calibrated state for testing frame conventions independently of EKF.
struct State {
    struct { int imu_model = 0; } _options;
    double _timestamp = 1;
    D velocity{2, 0, 0};
    D offset = D::Zero();
    M orientation = M::Identity();
    State *_imu = this, *_calib_dt_CAMtoIMU = this, *_calib_imu_ACCtoIMU = this,
          *_calib_imu_GYROtoIMU = this, *_calib_imu_da = this, *_calib_imu_dw = this, *_calib_imu_tg = this;
    std::array<State *, 1> _calib_IMUtoCAM{this};
    M Rot() const { return orientation; }
    D vel() const { return velocity; }
    D pos() const { return offset; }
    D bias_g() const { return D::Zero(); }
    D bias_a() const { return D::Zero(); }
    D value() const { return D::Zero(); }
    static M Dm(int, D) { return M::Identity(); }
    static M Tg(D) { return M::Zero(); }
};

struct Sample { double timestamp; D wm, am; };

static void propagate(State &s, const D &w = D::Zero(), const D &a = D::Zero(), bool gap = false)
{
    GyroFlow flow;
    for (int i = 0; i <= 11; ++i)
        if (!gap || i < 4 || i > 6)
            flow.push(Sample{1. + i * .005, w, a + D(0, 0, 9.81)});
    flow.prepare(1., s, true);
    assert(!flow_prior.valid);
    flow.prepare(1.05, s, true);
}

int main()
{
    State s;
    unsetenv("OPENVINS_FLOW_TRANSLATION");
    unsetenv("OPENVINS_IVE_ADAPTIVE");
    propagate(s);
    assert(!flow_prior.valid);
    setenv("OPENVINS_FLOW_TRANSLATION", "1", 1);
    propagate(s);
    assert(flow_prior.valid && flow_prior.depth.translation.isApprox(V(-.1f, 0, 0)));
    propagate(s, D::Zero(), D(0, 4, 0));
    assert(flow_prior.depth.translation.isApprox(V(-.1f, -.005f, 0)));
    propagate(s, D::Zero(), D::Zero(), true);
    assert(!flow_prior.valid && flow_prior.depth.translation.isZero());
    // A one-frame-old snapshot needs velocity integration up to the LK
    // source time, but must not include the first interval's displacement.
    {
        GyroFlow flow;
        auto state = flow.snapshot(s);
        s.velocity.setZero(); // Subsequent corrections cannot alias the snapshot.
        for (int i = 0; i <= 21; ++i)
            flow.push(Sample{1. + i * .005, D::Zero(), D(0, 4, 9.81)});
        flow.prepare(1.05, state, true);
        flow.prepare(1.10, state, true);
        assert(flow_prior.valid && flow_prior.depth.translation.isApprox(V(-.1f, -.015f, 0)));
    }
    {
        GyroFlow flow;
        auto state = flow.snapshot(s);
        state.velocity = D(2, 0, 0);
        for (int i = 0; i <= 21; ++i)
            if (i < 3 || i > 6)
                flow.push(Sample{1. + i * .005, D(0, 0, 2), D(0, 0, 9.81)});
        flow.prepare(1.05, state, true);
        flow.prepare(1.10, state, true);
        assert(flow_prior.valid && flow_prior.depth.translation.isZero());
        assert(flow_prior.rotation.isApprox(Eigen::AngleAxisf(-.1f, V::UnitZ()).toRotationMatrix()));
    }
    s.velocity.setZero();
    s.offset = D(.2, 0, 0);
    propagate(s, D(0, 0, 2));
    assert(flow_prior.depth.translation.isApprox((s.offset.cast<float>() - flow_prior.rotation * s.offset.cast<float>()).eval(), 1e-5f));

    FlowDepth d;
    d.translate = d.adaptive = true;
    d.begin(0, .05);
    d.translation = V(-.2f, 0, 0);
    // Synthetic plane z=4, camera moved right, hence pixels move left.
    for (int y = -2; y <= 2; ++y)
        for (int x = -2; x <= 2; ++x) {
            const V pt(x, y, 4);
            d.observe((y+2)*5 + x+2, pt - d.translation, pt);
        }
    d.begin(.05, .10);
    d.translation = V(-.4f, 0, 0);
    d.fit();
    d.shallow.assign(2, 0);
    const V axis = V::UnitZ();
    for (size_t i = 0; i < 2; ++i) {
        V ray = d.predict(i, i == 0 ? 12 : 100, axis, axis, 300);
        assert(ray.isApprox(V(-.1f, 0, 1)) && d.shallow[i]);
    }
    d.begin(.15, .20); // stale depth must not survive a skipped frame
    d.translation = V(-.4f, 0, 0);
    d.fit();
    d.shallow.assign(1, 0);
    assert(d.predict(0, 12, axis, axis, 300).isApprox(axis) && !d.shallow[0]);
    d.observe(8, axis, axis);
    d.observe(9, axis, V(0, .1f, 1));
    assert(d.predict(0, 8, axis, axis, 300).isApprox(axis));
    assert(d.predict(0, 9, axis, axis, 300).isApprox(axis));
}
