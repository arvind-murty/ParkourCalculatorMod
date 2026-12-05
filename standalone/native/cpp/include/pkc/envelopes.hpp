// reachability/intervals: conservative X/Z state boxes, interaction phases and
// travel radii for one movement model, and the interaction screens over them.
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/value.hpp"

namespace pkc {

inline constexpr double kRowWidening = 1e-7;  // how far a state box tightened by a row sits outside that row

// The envelopes of `problem`, without a `model` entry (callers that need it attach the problem themselves).
Value reachable_envelopes(const Value& problem, const Value& y, std::optional<std::int64_t> parent_ticks);

// Whether `interaction` is reachable within `envelopes`; `objective` may be null. A refined screen of envelopes with a
// model runs the disk screen.
Value interaction_reachability(const Value& envelopes, const Value& interaction, bool refine = false,
                               const Value* objective = nullptr);

// interaction_reachability_many(envelopes, interactions).
Value interaction_reachability_many(const Value& envelopes, const Value& interactions);

}  // namespace pkc
