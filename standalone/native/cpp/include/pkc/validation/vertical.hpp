// Independent check of a selected vertical/contact schedule.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// validate_vertical_schedule(route, profile, plan): {feasible, vertical, y, vy, onGround}.
Value validate_vertical_schedule(const Value& route, const Value& profile, const Value& plan);

}  // namespace pkc
