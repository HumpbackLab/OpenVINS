// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

namespace nano_ekf {

// Spread dense groups across their last four possible update frames.
// 'due' already includes lost tracks and anything at the oldest clone.
// Pull work forward only into spare capacity. Rounding down keeps isolated
// tracks until their normal update instead of cutting every track short.
template<class Track, class Clones>
std::size_t stagger_tracks(std::vector<Track> &due, const std::vector<Track> &active,
                           const Clones &clones, std::size_t limit)
{
    constexpr std::size_t horizon = 3;
    const auto full = clones.size();
    if (full < 8 || due.size() >= limit) return 0;

    std::array<std::vector<Track>, horizon> buckets;
    for (const auto &track : active) {
        if (track->timestamps.size() != 1) continue;
        const auto &times = track->timestamps.begin()->second;
        if (times.size() >= full || times.size() < full - horizon) continue;
        // Only a contiguous suffix of the current clones is eligible.
        // This excludes stale observations, holes and all due tracks.
        auto clone = clones.rbegin();
        bool contiguous = true;
        for (auto it = times.rbegin(); it != times.rend(); ++it, ++clone) {
            if (*it != clone->first) {
                contiguous = false;
                break;
            }
        }
        if (contiguous) buckets[full - times.size() - 1].push_back(track);
    }

    // For every deadline, estimate the load per frame needed to finish
    // the cumulative group by then. Serve earliest deadlines first.
    const auto original = due.size();
    std::size_t count = original, target = original;
    for (std::size_t i = 0; i < horizon; ++i) {
        count += buckets[i].size();
        target = std::max(target, count / (i + 2));
    }
    target = std::min(target, limit);
    for (auto &bucket : buckets) {
        if (due.size() == target) break;
        std::sort(bucket.begin(), bucket.end(), [](const Track &a, const Track &b) { return a->featid < b->featid; });
        const auto take = std::min(bucket.size(), target - due.size());
        due.insert(due.end(), bucket.begin(), bucket.begin() + take);
    }
    return due.size() - original;
}

} // namespace nano_ekf
