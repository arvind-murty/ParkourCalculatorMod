// Route movement units, refusing route ladder events.
#pragma once

#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Refuses a route request's ladder events.
void validate_ladder_events(Object& route);
// Each leg's movement units: its profile's generated units, checked against the profile's inputs, or the default
// movement program for a leg without a profile.
std::vector<std::vector<MovementUnit>> route_movement_units(const Route& route);

}  // namespace pkc
