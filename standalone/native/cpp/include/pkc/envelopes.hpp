// reachability/intervals: conservative X/Z state boxes, interaction phases and
// travel radii for one movement model, and the interaction screens over them.
#pragma once

#include <cstdint>
#include <optional>

#include "pkc/numerics/model.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The envelopes of `model`, without a `model` entry (callers that need it attach the model themselves).
Value reachable_envelopes(const Model& model, const Value& y, std::optional<std::int64_t> parent_ticks);

// Whether `interaction` is reachable within `envelopes`; `objective` may be null. A refined screen of envelopes with a
// model runs the disk screen.
Value interaction_reachability(const Value& envelopes, const Value& interaction, bool refine = false,
                               const Value* objective = nullptr);

// interaction_reachability_many(envelopes, interactions).
Value interaction_reachability_many(const Value& envelopes, const Value& interactions);

}  // namespace pkc
