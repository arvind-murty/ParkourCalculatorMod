// The JSON inputs the ladder layer passes to the typed movement code: a vertical trace's (pkc/vertical.hpp
// trace_ladder_schedule) and a profile's unit timeline (movement/units.hpp). Malformed input throws
// std::invalid_argument.
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/units.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A scalar initial Y state: its position and velocity, with onGround and previousHorizontalCollision false when absent.
ScalarState initial_y_state(const Value& initial);

// A list of booleans named `name`, of `length` when given.
std::vector<bool> flag_list(const Value& values, const std::string& name,
                            std::optional<std::size_t> length = std::nullopt);

// Each tick's jump impulse, null or a number; a null list has no jumps.
std::vector<Nullable<Num>> impulse_list(const Value& jump, std::size_t ticks);

// A ladder profile's unit timeline.
ProfileTimeline profile_timeline(const Object& profile);

}  // namespace pkc
