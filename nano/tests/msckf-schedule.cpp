// SPDX-License-Identifier: GPL-3.0-or-later
#include "../msckf-schedule.h"

#include <cassert>
#include <map>
#include <memory>
#include <numeric>

struct Feature {
    size_t featid;
    std::map<int, std::vector<double>> timestamps;
};

using Track = std::shared_ptr<Feature>;
using Tracks = std::vector<Track>;
using Clones = std::map<double, int>;

static Track feature(size_t id, int age)
{
    auto track = std::make_shared<Feature>();
    track->featid = id;
    auto &times = track->timestamps[0];
    times.resize(age);
    std::iota(times.begin(), times.end(), 13 - age);
    return track;
}

int main()
{
    using nano_ekf::stagger_tracks;
    Clones clones;
    for (int i = 1; i <= 12; ++i) clones[i] = i;

    // 36 tracks with the same birthday become four groups of nine.
    Tracks active, due;
    for (size_t i = 36; i > 0; --i) active.push_back(feature(i, 9));
    for (int step = 0; step < 3; ++step) {
        due.clear();
        assert(stagger_tracks(due, active, clones, 40) == 9);
        for (int i = 0; i < 9; ++i)
            assert(due[i]->featid == static_cast<size_t>(step * 9 + i + 1));
        active.resize(active.size() - 9);
        clones.erase(clones.begin());
        clones[13 + step] = 13 + step;
        for (auto &track : active) track->timestamps[0].push_back(13 + step);
    }
    assert(active.size() == 9 && active.front()->timestamps[0].size() == 12);
    assert(stagger_tracks(due, active, clones, 40) == 0);

    clones.clear();
    for (int i = 1; i <= 12; ++i) clones[i] = i;
    Tracks urgent{feature(50, 12), feature(51, 12)};
    active = {feature(3, 9), feature(5, 10), feature(6, 11), feature(4, 11), feature(2, 11), feature(1, 11)};
    due = urgent;
    assert(stagger_tracks(due, active, clones, 2) == 0 && due == urgent);
    assert(stagger_tracks(due, active, clones, 3) == 1);
    assert(due.size() == 3 && due[0] == urgent[0] && due[1] == urgent[1] && due[2]->featid == 1);
    assert(stagger_tracks(due, active, clones, 2) == 0);

    // The later deadline sets the target, but the oldest track goes
    // first. Its ID is deliberately higher than the younger IDs.
    due.clear();
    active = {feature(50, 11), feature(4, 10), feature(3, 10), feature(2, 10), feature(1, 10), feature(5, 10)};
    assert(stagger_tracks(due, active, clones, 40) == 2);
    assert(due[0]->featid == 50 && due[1]->featid == 1);
    due = urgent;
    assert(stagger_tracks(due, active, clones, 40) == 0 && due == urgent);

    // No extra track is selected for a sparse window, a gap, a lost
    // feature, an old measurement outside the window or another camera.
    due.clear();
    auto gap = feature(1, 11);
    gap->timestamps[0].erase(gap->timestamps[0].begin() + 3);
    auto lost = feature(2, 12);
    lost->timestamps[0].pop_back();
    auto other = feature(3, 11);
    other->timestamps[1] = {12};
    auto stale = feature(4, 11);
    stale->timestamps[0][0] = 0;
    active = {gap, lost, other, stale, feature(5, 11), feature(6, 8), feature(7, 12)};
    assert(stagger_tracks(due, active, clones, 40) == 0 && due.empty());
    assert(stagger_tracks(due, active, Clones{}, 40) == 0);
}
