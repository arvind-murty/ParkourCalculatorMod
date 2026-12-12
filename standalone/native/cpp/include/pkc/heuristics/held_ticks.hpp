// The natural-fit test: whether the ticks held on a set of faces before the jump onto the next anchor fit their room.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc {

inline constexpr double kNaturalFitFactor = .7;  // the ticks fit when their room exceeds this share of their travel

// The room from the decision point to q, the held faces' point nearest the anchor's guide set, against the travel of
// full acceleration toward g, the guide set's point nearest q: the ticks fit when the room exceeds kNaturalFitFactor
// of the travel. A hop back onto its launch face is judged with that face alone held, over the hop's ticks.
struct NaturalFit {
    std::array<double, 2> q{}, g{};  // x, z
    double room{}, travel{};
    bool fits = false;
};

// The natural fit from the solved decision `point` and `velocity` (x, z), on the held faces' `held` regions, toward
// the anchor's guide set `anchor_set` (its x and z), over the held ticks' `magnitudes` and `frictions`.
// Along an edge of nearest points, the one nearest the decision point is q.
NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions);

}  // namespace pkc
