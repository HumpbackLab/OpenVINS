// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <vector>

namespace ov_core {

// Ordered database writes for one mono frame. A newly recovered track may
// also contain an observation at the preceding camera timestamp.
struct MonoTracks {
  struct Observation {
    size_t id;
    double timestamp;
    float x, y, nx, ny;
  };
  std::vector<Observation> observations;
  size_t tracked = 0;
};

} // namespace ov_core
