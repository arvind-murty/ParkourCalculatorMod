// File-local parts of choices.cpp that the C++ tests reach.
#pragma once

#include <string>

#include "pkc/value.hpp"

namespace pkc {

// A movement choice as JSON, with optional units and ladder events.
Value movement_choice_value(const std::string& kind, const Value& initial, const Object& trace, const Array& contacts,
                            const Array& units, const Array& ladder_events);

}  // namespace pkc
