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

// One allocation's evaluation: a feasible one's candidate and plan, and its attempt log entry (the status and the
// evaluation's details; the search sets the allocation, stage and leg).
struct RouteProbe {
    std::optional<Candidate> candidate;
    std::optional<Plan> plan;
    RouteAttempt attempt;
};

using RouteEvaluate = std::function<RouteProbe(const std::vector<std::int64_t>& allocation, const std::string& stage,
                                               const Candidate* parent, double seconds)>;

// The run-tick allocation search over the route's run bounds; evaluate(allocation, stage, parent, seconds) scores one.
SolveResult search_allocations(const Route& route, const RouteEvaluate& evaluate, double seconds, bool improve,
                              bool rank_equal_cost, const SolveHooks& hooks);

}  // namespace pkc
