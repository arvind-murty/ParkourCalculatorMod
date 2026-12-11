// Minimum held ticks: whether a strat (run ticks, then jumps on the held faces, before the jump onto the anchor) fits
// naturally.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/airtimes.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"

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

// The longest airtime that joins a face to the take-off face.
inline constexpr std::int64_t kJoinAirtime = 3;

// A jump between held faces, as the airtime table gives it from `from`.
struct HeldJump {
    std::string from;
    JumpKind kind = JumpKind::jump;
    std::optional<std::string> via;
    std::string to;
    std::int64_t airtime = 0;
};

// The take-off face and the faces joined to it, and the jumps between them (a strat's jumps).
struct HeldSet {
    std::vector<std::string> faces;  // the take-off face first, then the joined faces in table order
    std::vector<HeldJump> jumps;     // by held face, then as the airtime table orders them
};

// A face's airtime table, its feet at the face's plane (InteractionGate::airtimes).
using AirtimeTable = std::function<const std::vector<LaunchJump>&(const Face& launch)>;

// The held set of `take_off`: the faces a step up onto a step neighbour, a slab boost or another jump of at most
// kJoinAirtime joins to it, in either direction, not grown further; walk-offs never join. A jump counts only where a flight of its airtime
// reaches the face (flight_reaches), and only for the movement `types` searched.
HeldSet held_set(const SceneGeometry& geometry, const std::string& take_off, const AirtimeTable& airtimes,
                 const std::vector<MovementType>& types);

}  // namespace pkc
