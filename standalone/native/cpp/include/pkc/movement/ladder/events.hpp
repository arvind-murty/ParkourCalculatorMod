// Route movement units, refusing route ladder events.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// Refuses route ladder events and sets the route's movementUnits.
void validate_ladder_events(Object& route);

}  // namespace pkc
