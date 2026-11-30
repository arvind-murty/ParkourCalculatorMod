// File-local parts of repair.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// The contact conflicts of the candidate against the plan's checks.
Array contact_conflicts(const Array& checks, const Object& plan, const Object& candidate);
// The timeline of the passages' gates over the events.
Array gate_timeline(const Array& passages, const Array& events);

}  // namespace pkc
