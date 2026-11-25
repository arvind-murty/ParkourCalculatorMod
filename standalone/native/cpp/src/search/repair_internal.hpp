// File-local parts of repair.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// constraints/contacts.contact_conflicts(checks, plan, candidate).
Array contact_conflicts(const Array& checks, const Object& plan, const Object& candidate);
// constraints/avoidance.gate_timeline(passages, events).
Array gate_timeline(const Array& passages, const Array& events);

}  // namespace pkc
