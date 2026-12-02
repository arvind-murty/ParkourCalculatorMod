// File-local parts of ordered_route.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The objective's seed for a numerical problem.
Value objective_seed(const Object& problem);

}  // namespace pkc
