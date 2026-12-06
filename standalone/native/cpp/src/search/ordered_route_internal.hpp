// File-local parts of ordered_route.cpp that the C++ tests reach.
#pragma once

#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/search/ordered_route.hpp"

namespace pkc {

// The objective's seed for a numerical problem.
std::vector<double> objective_seed(const Problem& problem);

}  // namespace pkc
