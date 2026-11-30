// Continuous request checks.
#pragma once

#include <string>

#include "pkc/value.hpp"

namespace pkc {

// The checked request with its defaults filled in, in its key order. An invalid
// request throws std::invalid_argument.
Value prepare_problem(const Value& request);

// fingerprint(problem): SHA-256 of the problem without its run settings.
std::string fingerprint(const Value& problem);

}  // namespace pkc
