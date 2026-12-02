// File-local parts of repair.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// The contact conflicts of the candidate against the checks.
Array contact_conflicts(const Array& checks, const Object& candidate);
// The timeline of the passages' gates.
Array gate_timeline(const Array& passages);

}  // namespace pkc
