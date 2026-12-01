#include "pkc/numerics/continuation.hpp"

#include <chrono>
#include <functional>
#include <cmath>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "numerics/continuation_internal.hpp"
#include "pkc/numerics/model.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::json_eq;

Object request() {
    Object r = problem();
    put(r, "velocity", json("[0, 0]"));
    put(r, "magnitude", json("[0.1, 0.1]"));
    put(r, "base", json("[0, 0]"));
    put(r, "threshold", real(0.005));
    put(r, "yaw", json("[180, 180]"));
    return fields(to_value(prepare_problem(object(r))));
}

// The prepared request with `changes` set after preparation.
Object updated(Object r, std::initializer_list<std::pair<const char*, Value>> changes) {
    for (const auto& [name, value] : changes) put(r, name, value);
    return r;
}

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

using test::almost_equal;

TEST(ContinuationTests, FailedPhaseCannotDisplaceValidPathForPolishing) {
    Object r = request();
    put(r, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.1}])"));
    std::vector<std::tuple<std::string, Value, Value>> calls;
    std::vector<Value> events;
    const Phase phase = [&](const Problem&, const Value& yaw, const Value& pattern, double, bool,
                            const std::function<bool(const Value&)>& consider, const std::string& kind,
                            const std::string&) -> std::pair<Value, std::string> {
        calls.emplace_back(kind, yaw, pattern);
        if (kind == "zero_events") {
            EXPECT_TRUE(consider(json("[0, 0]")));
            return {json("[180, 180]"), "Maximum_WallTime_Exceeded"};
        }
        if (kind == "incumbent_polish") {
            EXPECT_TRUE(json_eq(json("[0, 0]"), yaw));
            EXPECT_TRUE(json_eq(json("[[0, 0], [1, 0]]"), pattern));
            return {yaw, "Solve_Succeeded"};
        }
        return {yaw, "Solve_Succeeded"};
    };
    const std::string status = run(prepare_problem(object(r)), phase, [](const Value&) { return json("[[0, 0], [-1, 0]]"); },
                                   [&](const Value& event) { events.push_back(event); }, monotonic);
    EXPECT_EQ("Solve_Succeeded", status);
    std::vector<std::string> kinds;
    for (const auto& c : calls) kinds.push_back(std::get<0>(c));
    EXPECT_EQ((std::vector<std::string>{"carry", "zero_events", "incumbent_polish"}), kinds);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(events.back(), "yaw")));
}

TEST(ContinuationTests, FallbackIsExploredAfterSuccessfulIncumbentPolish) {
    const Object r = updated(request(), {{"yaw", json("[0, 0]")}, {"fallbackYaw", json("[90, 90]")}});
    std::vector<std::tuple<std::string, std::string, double>> calls;
    std::vector<Value> events;
    const Phase phase = [&](const Problem&, const Value& yaw, const Value&, double seconds, bool,
                            const std::function<bool(const Value&)>&, const std::string& kind,
                            const std::string& seed) -> std::pair<Value, std::string> {
        calls.emplace_back(kind, seed, seconds);
        return {yaw, "Solve_Succeeded"};
    };
    run(prepare_problem(object(r)), phase, [](const Value&) { return json("[[0, 0], [0, 1]]"); },
        [&](const Value& event) { events.push_back(event); }, monotonic);
    std::vector<std::pair<std::string, std::string>> kinds;
    for (const auto& c : calls) kinds.emplace_back(std::get<0>(c), std::get<1>(c));
    EXPECT_EQ((std::vector<std::pair<std::string, std::string>>{
                  {"incumbent_polish", "initial"}, {"carry", "fallback"}, {"zero_events", "fallback"}}),
              kinds);
    ASSERT_FALSE(calls.empty());
    EXPECT_LE(std::get<2>(calls[0]), std::get<double>(at(r, "seconds").data) * 0.4);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(events.back(), "yaw")));
}

TEST(ContinuationTests, IncumbentTracksMinimizationAndRejectsInvalidPaths) {
    Object r = request();
    put(r, "objective", object(with(fields(at(r, "objective")), "sense", text("MIN"))));
    put(r, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "LE", "rhs": 170}])"));
    const Problem problem_value = prepare_problem(object(r));
    std::vector<Value> events;
    const std::function<void(const Value&)> emit = [&](const Value& event) { events.push_back(event); };
    ContinuationIncumbent incumbent(problem_value, emit);
    EXPECT_TRUE(incumbent.consider(json("[0, 0]")));
    EXPECT_FALSE(incumbent.consider(json("[180, 180]")));
    EXPECT_TRUE(incumbent.consider(json("[90, 90]")));
    EXPECT_TRUE(incumbent.consider(json("[0, 0]")));
    ASSERT_TRUE(incumbent.best.has_value());
    EXPECT_TRUE(json_eq(json("[90, 90]"), numbers(incumbent.best->yaw)));
    EXPECT_EQ(2u, events.size());
}

TEST(ContinuationTests, ZeroThresholdUsesFallbackWithoutInertiaInference) {
    const Object r = updated(request(), {{"threshold", integer_value(0)},
                                         {"fallbackYaw", json("[90, 90]")},
                                         {"seconds", integer_value(1)},
                                         {"stopOnFeasible", boolean(false)}});
    std::vector<std::tuple<std::string, double, Value>> calls;
    std::vector<Value> events;
    double now = 0.;
    const Phase phase = [&](const Problem&, const Value& yaw, const Value& pattern, double seconds, bool,
                            const std::function<bool(const Value&)>& consider, const std::string&,
                            const std::string& seed) -> std::pair<Value, std::string> {
        calls.emplace_back(seed, seconds, pattern);
        now += seconds;
        if (seed == "fallback") consider(json("[0, 0]"));
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const Value&) {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return kNull;
        },
        [&](const Value& event) { events.push_back(event); }, [&] { return now; });
    std::vector<std::string> seeds;
    double total = 0.;
    bool free = true;
    for (const auto& [seed, seconds, pattern] : calls) {
        seeds.push_back(seed);
        total += seconds;
        free = free && json_equal(json("[[2, 2], [2, 2]]"), pattern);
    }
    EXPECT_EQ((std::vector<std::string>{"initial", "fallback"}), seeds);
    EXPECT_TRUE(almost_equal(total, 1.)) << total;
    EXPECT_TRUE(free);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(events.back(), "yaw")));
}

TEST(ContinuationTests, ARequestWithoutAWallLimitGivesEveryPhaseAnUnlimitedBudget) {
    const Object r = updated(request(), {{"threshold", integer_value(0)},
                                         {"fallbackYaw", json("[90, 90]")},
                                         {"seconds", kNull},
                                         {"stopOnFeasible", boolean(false)}});
    std::vector<std::pair<std::string, double>> calls;
    double now = 0.;
    const Phase phase = [&](const Problem&, const Value& yaw, const Value&, double seconds, bool,
                            const std::function<bool(const Value&)>&, const std::string&,
                            const std::string& seed) -> std::pair<Value, std::string> {
        calls.emplace_back(seed, seconds);
        now += 1e6;  // however long a phase takes, the next one still runs
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const Value&) {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return kNull;
        },
        [](const Value&) {}, [&] { return now; });
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ((std::vector<std::pair<std::string, double>>{{"initial", inf}, {"fallback", inf}}), calls);
}

TEST(ContinuationTests, ZeroThresholdFailedFallbackPreservesValidIncumbent) {
    Object r = updated(request(),
                       {{"threshold", integer_value(0)}, {"yaw", json("[0, 0]")}, {"fallbackYaw", json("[90, 90]")}});
    put(r, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.1}])"));
    std::vector<Value> events;
    const Phase phase = [](const Problem&, const Value&, const Value&, double, bool,
                           const std::function<bool(const Value&)>&, const std::string&,
                           const std::string&) -> std::pair<Value, std::string> {
        return {json("[180, 180]"), "Maximum_WallTime_Exceeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const Value&) {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return kNull;
        },
        [&](const Value& event) { events.push_back(event); }, monotonic);
    EXPECT_EQ(1u, events.size());
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(events[0], "yaw")));
}

TEST(ContinuationTests, ExplicitPatternIsPreserved) {
    Object r = request();
    put(r, "inertiaPattern", json("[[0, 0], [-1, 0]]"));
    std::vector<Value> calls;
    const Phase phase = [&](const Problem&, const Value& yaw, const Value& pattern, double, bool,
                            const std::function<bool(const Value&)>&, const std::string&,
                            const std::string&) -> std::pair<Value, std::string> {
        calls.push_back(pattern);
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const Value&) {
            ADD_FAILURE() << "Explicit pattern was reinferred";
            return kNull;
        },
        [](const Value&) {}, monotonic);
    EXPECT_TRUE(json_eq(array({at(r, "inertiaPattern")}), array(calls)));
}

}  // namespace
}  // namespace pkc
