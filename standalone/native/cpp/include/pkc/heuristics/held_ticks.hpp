// The natural-fit test: whether the ticks before a constrained position (held on a face, or reaching a landing or a
// stepping case's region) fit the room toward the next anchor.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc {

inline constexpr double kNaturalFitFactor = .7;  // the ticks fit when their room exceeds this share of their travel

// The room from the decision point to q, the held regions' point nearest the anchor's guide set, against the travel of
// full acceleration toward g, the guide set's point nearest q: the ticks fit when the room exceeds kNaturalFitFactor
// of the travel. A hop back onto its launch face is judged on that face's region its landing's rows bind, over the
// inputs to the state they bind (O11), by the one measurement measure_moves (search/node) gives each prepared move.
// A position after a ceiling hit is reached through the ceiling's region: its room is the shortest path from the
// decision point through that region to q, and `via` is where that path meets it.
struct NaturalFit {
    std::array<double, 2> q{}, g{};  // x, z
    double room{}, travel{};
    bool fits = false;
    std::optional<std::array<double, 2>> via;  // x, z
};

// The natural fit from the solved decision `point` and `velocity` (x, z), on the `held` regions, toward the anchor's
// guide set `anchor_set` (its x and z), over the measured ticks' `magnitudes` and `frictions`.
// Along an edge of nearest points, the one nearest the decision point is q. With `via` regions the room runs through
// the nearest of them on its way to q; q, g and the travel are the same as without.
NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions,
                       const std::vector<Region>& via = {});

}  // namespace pkc
