// Minimum held ticks: whether a strat (run ticks, then jumps on the held faces, before the jump onto the anchor) fits
// naturally.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc {

// The room from the decision point to q, the held set's point nearest the anchor's guide set, against the travel of
// full acceleration toward g, the guide set's point nearest q: the strat fits when the room exceeds
// kSameFaceFitFactor of the travel.
struct NaturalFit {
    std::array<double, 2> q{}, g{};  // x, z
    double room{}, travel{};
    bool fits = false;
};

// The natural fit of a strat from the solved decision `point` and `velocity` (x, z), on the held faces' `held` regions,
// toward the anchor's guide set `anchor_set` (its x and z), over the strat's held ticks' `magnitudes` and `frictions`.
// Along an edge of nearest points, the one nearest the decision point is q.
NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions);

// A strat's held ticks as the coefficient compiler's schedule: each run tick on the ground, each jump its jump tick on
// the ground then its airborne ticks.
struct StratTicks {
    std::vector<bool> grounded, jump;
};
StratTicks strat_ticks(std::int64_t run_ticks, const std::vector<std::int64_t>& airtimes);

}  // namespace pkc
