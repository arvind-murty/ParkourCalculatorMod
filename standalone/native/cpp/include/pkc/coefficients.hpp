// The movement coefficients for one coefficient request (screen.hpp's coefficient_request).
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// Throws std::invalid_argument for a request the coefficient tables do not cover.
Value compile_coefficients(const Value& request);

}  // namespace pkc
