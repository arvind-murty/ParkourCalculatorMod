// Optimistic remaining time between anchor landing regions, with the flight bound's state covers.
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct GuidePlan;  // search/anchors/policy.hpp

// The scene's motion bounds from a sampled compile: the stored horizontal speed and the largest movement after a
// support check, which pads a landing cover; a bound left out is unknown.
struct MotionBound {
    std::optional<Num> stored_speed_norm, movement_after_support_check, ground_magnitude;
};

// The optimistic remaining time of `program` from guide span `span`; `transfers` and `hard_latches` may be null.
// `hard_latches` is read for its keys.
Value remaining_bound(const GuidePlan& guides, std::int64_t span, const Program& program, const MotionBound& motion,
                      const Value& transfers, const Value& hard_latches);

}  // namespace pkc
