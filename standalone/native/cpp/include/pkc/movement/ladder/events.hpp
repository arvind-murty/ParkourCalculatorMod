// Route movement units, refusing route ladder events: movement/ladder/events.py.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// validate_ladder_events(route): refuses route ladder events and sets route['movementUnits'].
void validate_ladder_events(Object& route);

}  // namespace pkc
