#include "pkc/search/ordered_route.hpp"

#include <functional>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "pkc/vertical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kHalfWidth = f32(0.6) / 2;  // scene/route.HALF_WIDTH

Value filled(double v, std::int64_t n) { return array(Array(static_cast<std::size_t>(n), real(v))); }

// tests/support/acceptance.NoMovementCompiler.compile.
Value no_movement_compile(const Value&, const Value& plan, double) {
    const std::int64_t ticks = std::get<std::int64_t>(key(plan, "ticks").data);
    return object({{"magnitude", filled(0.0, ticks)}, {"friction", filled(.91, ticks)}, {"base", filled(0.0, ticks)}});
}

TEST(AcceptanceTests, NumericalRowToleranceCannotMakeANonoverlappingLandingValid) {
    const Value route = object(
        {{"version", integer_value(1)},
         {"initial", json(R"({"position": [0.5, 1, 0.5], "velocity": [0, 0, 0], "yaw": 0})")},
         {"blocks", array({json(R"({"bounds": [0, 1, 0, 1], "top": 1})"),
                           object({{"bounds", array({real(.5 + kHalfWidth + 5e-8), integer_value(2), integer_value(0),
                                                     integer_value(1)})},
                                   {"top", integer_value(1)}})})},
         {"airtimes", json("[12]")}, {"runBounds", json("[[0, 0]]")}, {"maxTotalRunTicks", integer_value(0)}});
    SolveHooks hooks;
    hooks.compile = no_movement_compile;
    // patch('parkour_solver.search.ordered_route.solve', return_value=...): every numerical solve returns this.
    hooks.solve = [](const Value&, double, bool, const std::function<void(const Value&)>&) {
        return object({{"status", text("feasible")}, {"feasible", boolean(true)},
                       {"candidate", object({{"yaw", filled(0.0, 12)}})}});
    };
    RouteSearch search;
    search.retries = 0;
    const Value result = find_route(route, hooks, search);
    EXPECT_TRUE(py_eq(json(R"("unknown")"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "best")));
    const Value attempts = key(result, "attempts");
    const Value diagnostics = key(items(attempts).at(0), "diagnostics");
    EXPECT_TRUE(py_truthy(key(items(diagnostics).at(0), "supportFailures")));
}

TEST(AcceptanceTests, CompilerFailureIsReportedWithoutSearchingMoreTicks) {
    const Value route = json(R"({"version": 1, "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]},
                                 "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [2, 3, 0, 1], "top": 1}],
                                 "airtimes": [12]})");
    SolveHooks hooks;
    hooks.compile = [](const Value&, const Value&, double) -> Value { throw std::runtime_error("test compiler failed"); };
    const Value result = find_route(route, hooks, RouteSearch{});
    EXPECT_TRUE(py_eq(json(R"("error")"), key(result, "status")));
    const Value attempts = key(result, "attempts");
    EXPECT_EQ(1u, items(attempts).size());
    ASSERT_FALSE(items(attempts).empty());
    EXPECT_NE(std::string::npos, as_text(key(items(attempts).at(0), "error")).find("test compiler failed"));
}

}  // namespace
}  // namespace pkc
