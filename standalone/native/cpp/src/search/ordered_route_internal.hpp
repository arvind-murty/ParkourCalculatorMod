// File-local parts of ordered_route.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The objective's seed for a numerical problem.
std::vector<Num> objective_seed(const Problem& problem);

// The run-tick allocation search over the route's run bounds; evaluate(allocation, stage, parent, seconds) scores one.
Value search_allocations(const Route& route,
                         const std::function<Value(const std::vector<std::int64_t>&, const std::string&, const Value&,
                                                   double)>& evaluate,
                         double seconds, bool improve, bool rank_equal_cost, const SolveHooks& hooks);

}  // namespace pkc
