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

Value to_value(const Envelopes& envelopes);
Envelopes envelopes_from_value(const Value& value);  // strict, as program_from_value

// The envelopes of `model`, without its model or model key (callers that need them attach them).
Envelopes reachable_envelopes(const Model& model, const Value& y, std::optional<std::int64_t> parent_ticks);

// Whether `interaction` is reachable within `envelopes`; `objective` may be null. A refined screen of envelopes with a
// model runs the disk screen.
Value interaction_reachability(const Envelopes& envelopes, const Value& interaction, bool refine = false,
                               const Value* objective = nullptr);

// interaction_reachability_many(envelopes, interactions).
Value interaction_reachability_many(const Envelopes& envelopes, const Value& interactions);

}  // namespace pkc
