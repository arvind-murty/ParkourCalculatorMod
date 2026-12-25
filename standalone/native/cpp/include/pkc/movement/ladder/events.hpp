// Refusing route ladder events.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// Refuses a route request's ladder events.
void validate_ladder_events(Object& route);

}  // namespace pkc
