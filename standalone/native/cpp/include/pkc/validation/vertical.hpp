// Independent check of a selected vertical/contact schedule.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// validate_vertical_schedule(route, profiles, plan): {feasible, vertical, y, vy, onGround}.
Value validate_vertical_schedule(const Route& route, const Value& profiles, const Value& plan);

}  // namespace pkc
