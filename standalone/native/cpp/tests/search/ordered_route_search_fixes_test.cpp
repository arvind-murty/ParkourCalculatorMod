// search/ordered_route.find_route: tests/unit/search/test_search_fixes.py's SearchFixTests case on it.
#include "pkc/search/ordered_route.hpp"

#include <functional>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/validation/numerical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value filled(double v, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), real(v))); }

// tests/support/acceptance.NoMovementCompiler.compile.
Value no_movement_compile(const Value&, const Value& plan, double) {
    const std::int64_t ticks = std::get<std::int64_t>(key(plan, "ticks").data);
    return object({{"magnitude", filled(0.0, ticks)}, {"friction", filled(.91, ticks)}, {"base", filled(0.0, ticks)}});
}

TEST(SearchFixTests, OnlyCompletePlansPublishOuterIncumbents) {
    // tests/support/ordered_route.route(2), with three equal blocks, runBounds [[1, 1], [1, 1]] and maxTotalRunTicks 2.
    const Value request = json(R"({"version": 1, "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": -90},
                                   "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [0, 1, 0, 1], "top": 1},
                                              {"bounds": [0, 1, 0, 1], "top": 1}],
                                   "airtimes": [12, 12], "runBounds": [[1, 1], [1, 1]], "maxTotalRunTicks": 2})");
    std::vector<Value> seen;
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    // patch('parkour_solver.search.ordered_route.solve', side_effect=solve).
    hooks.solve = [](const Value& problem, double, bool, const std::function<void(const Value&)>& on_incumbent) {
        const Value candidate = validate(problem, key(problem, "yaw"));
        on_incumbent(candidate);
        return object({{"status", text("feasible")}, {"feasible", boolean(true)}, {"candidate", candidate}});
    };
    RouteSearch search;
    search.on_candidate = [&](const Value& best) { seen.push_back(best); };
    const Value result = find_route(request, hooks, search);
    EXPECT_TRUE(py_eq(text("feasible"), key(result, "status")));
    Array ticks;
    for (const Value& p : seen) ticks.push_back(key(key(p, "plan"), "ticks"));
    EXPECT_TRUE(py_eq(json("[26]"), array(ticks)));
    ASSERT_FALSE(seen.empty());
    EXPECT_TRUE(py_eq(json("[1, 1]"), key(seen[0], "allocation")));
    EXPECT_TRUE(py_eq(json("[0.5, 0.5]"), items(key(key(seen[0], "candidate"), "positions")).at(0)));  // position[::2]
}

}  // namespace
}  // namespace pkc
