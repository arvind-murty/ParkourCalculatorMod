// reachability/intervals: conservative X/Z state boxes, interaction phases and
// travel radii for one movement model, and the interaction screens over them.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

using Interval = std::array<Num, 2>;  // [lo, hi]

struct SpaceBox {  // keys X, Y, Z
    Interval x, y, z;
};

// The boxes a tick's movement sweeps in its Y, then X, then Z phase.
struct PhaseBoxes {
    SpaceBox y, x, z;
};

// The reachable states of a movement model. `contradiction` is null, or the proof that no path exists; `origin` is the
// exact start position, null for an interval start.
struct Envelopes {
    std::vector<SpaceBox> states;
    std::vector<PhaseBoxes> phases;
    std::vector<std::array<std::array<Num, 2>, 2>> velocities;  // per state: (X, Z) lows, then (X, Z) highs
    Value contradiction;
    std::vector<Num> radii;  // the travel radius after each tick
    Nullable<std::array<Num, 2>> origin;
    std::optional<Model> model;            // a refined screen runs the disk screen over it
    std::optional<std::string> model_key;  // the digest of the model's coefficients
};

// A box an interaction reaches at `tick`: in the state itself, or in the Y, X or Z phase of that tick's movement.
struct InteractionRegion {
    std::int64_t tick = 0;
    std::string phase = "state";
    Box bounds;
    bool interior = false;  // the reach must overlap the box, not only touch it
};

// An interaction is reachable when every row and region is; one with alternatives when any alternative is.
struct Interaction {
    std::vector<ConstraintRow> rows;
    std::vector<InteractionRegion> regions;
    std::vector<Interaction> alternatives;
};

// The interaction reaching `bounds` at `tick` in any of `phases`: one single-region alternative per phase.
Interaction phase_alternatives(std::int64_t tick, const Box& bounds, const std::vector<std::string>& phases,
                               bool interior);

Value to_value(const Envelopes& envelopes);
Envelopes envelopes_from_value(const Value& value);  // strict, as program_from_value

// The envelopes of `model`, without its model or model key (callers that need them attach them).
Envelopes reachable_envelopes(const Model& model, const Value& y, std::optional<std::int64_t> parent_ticks);

// Whether `interaction` is reachable within `envelopes`; `objective` may be null. A refined screen of envelopes with a
// model runs the disk screen.
Value interaction_reachability(const Envelopes& envelopes, const Interaction& interaction, bool refine = false,
                               const Objective* objective = nullptr);

// One interaction_reachability proof per interaction.
Array interaction_reachability_many(const Envelopes& envelopes, const std::vector<Interaction>& interactions);

}  // namespace pkc
