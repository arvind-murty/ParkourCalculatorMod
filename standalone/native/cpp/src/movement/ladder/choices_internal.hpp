// File-local parts of choices.cpp that the C++ tests reach.
#pragma once

#include <string>

#include "pkc/value.hpp"

namespace pkc {

// program.movement_choice(kind, initial, trace, contacts=contacts, units=units, ladder_events=ladder_events)
Value movement_choice_value(const std::string& kind, const Value& initial, const Object& trace, const Array& contacts,
                            const Array& units, const Array& ladder_events);

}  // namespace pkc
