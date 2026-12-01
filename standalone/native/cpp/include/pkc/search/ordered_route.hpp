// Run-allocation search over one scheduled route, with the services it calls (compiler, numerical solver, work budget)
// as hooks. Routes with passages, wall hits or ladder events throw Unsupported.
#pragma once

#include <string>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "pkc/scene/route.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A numerical solve: (problem, seconds, stop_on_feasible, on_incumbent) -> a solve_numerical result.
using NumericalSolve =
    std::function<NumericalResult(const Problem& problem, double seconds, bool stop_on_feasible,
                                  const std::function<void(const Candidate& candidate)>& on_incumbent)>;

// The services the node solve calls back into. Empty work hooks mean no work accounting; an empty `cancelled`
// never cancels. A hook that runs out of time throws Timeout; invalid input std::invalid_argument; other failures
// std::runtime_error.
struct SolveHooks {
    std::function<Value(const Value& route, const Value& plan, double seconds)> compile;
    std::function<Value(const Value& route, double seconds)> derive_footprints, derive_standing_footprints;
    // the compiler's scene check of the replayed positions, movement and ground
    std::function<Value(const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                        double seconds, const Value& contacts, const Object& contract)>
        check_scene;
    NumericalSolve solve;  // the numerical solve (numerics/solver.hpp)
    std::function<void()> work_check;
    std::function<void(const Problem& problem)> work_proposal, work_before_solve;
    std::function<void(const Value& best)> work_accepted;
    std::function<bool()> cancelled;

    bool is_cancelled() const { return cancelled && cancelled(); }
};

// A route search's witness: the cheapest allocation's candidate and the plan it solved.
struct RouteBest {
    std::vector<std::int64_t> allocation;
    std::int64_t cost = 0;
    Candidate candidate;
    Value problem_hash;  // the solved problem's hash, or null
    Plan plan;
    std::optional<std::int64_t> ground_run_ticks;
    std::optional<Value> route;
};

// A node solve's result: the route search's, which the repair loop and the node solve extend.
struct SolveResult {
    std::string status;
    Nullable<RouteBest> best;
    std::int64_t lower_bound = 0;
    bool minimum_proven = false;
    Array unresolved;  // the unknown attempts cheaper than the best
    std::int64_t unknown_attempts = 0;
    Array attempts;
    std::int64_t backtracks = 0;
    Array unresolved_equal_cost;
    std::string termination;
    Num elapsed_seconds;
    std::string search_policy;
    Value source;
    std::string validation_level, game_replay;
    std::optional<std::int64_t> mandatory_ground_ticks;
};

Value to_value(const RouteBest& best);
Value to_value(const SolveResult& result);
RouteBest route_best_from_value(const Value& value);
SolveResult solve_result_from_value(const Value& value);

struct RouteSearch {
    double seconds = 60, candidate_seconds = 2;
    std::int64_t retries = 1;
    bool improve = false, rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    NumericalSolve numerical;                             // empty: hooks.solve
    std::function<void(const RouteBest& best)> on_candidate;  // may be empty
};

// find_route(request, compiler, ...).
SolveResult find_route(const Value& request, const SolveHooks& hooks, const RouteSearch& search);

// The rank of a best candidate as [ticks, signed objective].
Value candidate_rank(const RouteBest& best, const Value& objective);
Value candidate_rank(const Value& best, const Value& objective);
bool rank_less(const Value& a, const Value& b);  // lexicographic comparison of two ranks

}  // namespace pkc
