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
#include "numerics/records.hpp"
#include "schema.hpp"
#include "pkc/numerics/model.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::json_eq;

std::vector<double> facings(const char* text) { return nums(json(text)); }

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
    std::vector<std::tuple<WorkerPhaseKind, std::vector<double>, std::vector<Branches>>> calls;
    std::vector<std::vector<double>> events;
    const Phase phase = [&](const Problem&, const std::vector<double>& yaw, const std::vector<Branches>& pattern,
                            double, bool,
                            const std::function<bool(const std::vector<double>&)>& consider, WorkerPhaseKind kind,
                            WorkerSeed) -> std::pair<std::vector<double>, std::string> {
        calls.emplace_back(kind, yaw, pattern);
        if (kind == WorkerPhaseKind::zero_events) {
            EXPECT_TRUE(consider(facings("[0, 0]")));
            return {facings("[180, 180]"), "Maximum_WallTime_Exceeded"};
        }
        if (kind == WorkerPhaseKind::incumbent_polish) {
            EXPECT_TRUE(json_eq(json("[0, 0]"), numbers(yaw)));
            EXPECT_EQ((std::vector<Branches>{{0, 0}, {1, 0}}), pattern);
            return {yaw, "Solve_Succeeded"};
        }
        return {yaw, "Solve_Succeeded"};
    };
    const std::string status = run(prepare_problem(object(r)), phase,
                                   [](const std::vector<double>&) { return std::vector<Branches>{{0, 0}, {-1, 0}}; },
                                   [&](const std::vector<double>& yaw) { events.push_back(yaw); }, monotonic);
    EXPECT_EQ("Solve_Succeeded", status);
    std::vector<WorkerPhaseKind> kinds;
    for (const auto& c : calls) kinds.push_back(std::get<0>(c));
    EXPECT_EQ((std::vector<WorkerPhaseKind>{WorkerPhaseKind::carry, WorkerPhaseKind::zero_events,
                                           WorkerPhaseKind::incumbent_polish}), kinds);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), numbers(events.back())));
}

TEST(ContinuationTests, FallbackIsExploredAfterSuccessfulIncumbentPolish) {
    const Object r = updated(request(), {{"yaw", json("[0, 0]")}, {"fallbackYaw", json("[90, 90]")}});
    std::vector<std::tuple<WorkerPhaseKind, WorkerSeed, double>> calls;
    std::vector<std::vector<double>> events;
    const Phase phase = [&](const Problem&, const std::vector<double>& yaw, const std::vector<Branches>&,
                            double seconds, bool,
                            const std::function<bool(const std::vector<double>&)>&, WorkerPhaseKind kind,
                            WorkerSeed seed) -> std::pair<std::vector<double>, std::string> {
        calls.emplace_back(kind, seed, seconds);
        return {yaw, "Solve_Succeeded"};
    };
    run(prepare_problem(object(r)), phase,
        [](const std::vector<double>&) { return std::vector<Branches>{{0, 0}, {0, 1}}; },
        [&](const std::vector<double>& yaw) { events.push_back(yaw); }, monotonic);
    std::vector<std::pair<WorkerPhaseKind, WorkerSeed>> kinds;
    for (const auto& c : calls) kinds.emplace_back(std::get<0>(c), std::get<1>(c));
    EXPECT_EQ((std::vector<std::pair<WorkerPhaseKind, WorkerSeed>>{
                  {WorkerPhaseKind::incumbent_polish, WorkerSeed::initial},
                  {WorkerPhaseKind::carry, WorkerSeed::fallback}, {WorkerPhaseKind::zero_events, WorkerSeed::fallback}}),
              kinds);
    ASSERT_FALSE(calls.empty());
    EXPECT_LE(std::get<2>(calls[0]), std::get<double>(at(r, "seconds").data) * 0.4);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), numbers(events.back())));
}

TEST(ContinuationTests, IncumbentTracksMinimizationAndRejectsInvalidPaths) {
    Object r = request();
    put(r, "objective", object(with(fields(at(r, "objective")), "sense", text("MIN"))));
    put(r, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "LE", "rhs": 170}])"));
    const Problem problem_value = prepare_problem(object(r));
    std::vector<std::vector<double>> events;
    const std::function<void(const std::vector<double>&)> emit = [&](const std::vector<double>& yaw) {
        events.push_back(yaw);
    };
    ContinuationIncumbent incumbent(problem_value, emit);
    EXPECT_TRUE(incumbent.consider(facings("[0, 0]")));
    EXPECT_FALSE(incumbent.consider(facings("[180, 180]")));
    EXPECT_TRUE(incumbent.consider(facings("[90, 90]")));
    EXPECT_TRUE(incumbent.consider(facings("[0, 0]")));
    ASSERT_TRUE(incumbent.best.has_value());
    EXPECT_TRUE(json_eq(json("[90, 90]"), numbers(incumbent.best->yaw)));
    EXPECT_EQ(2u, events.size());
}

TEST(ContinuationTests, ZeroThresholdUsesFallbackWithoutInertiaInference) {
    const Object r = updated(request(), {{"threshold", integer_value(0)},
                                         {"fallbackYaw", json("[90, 90]")},
                                         {"seconds", integer_value(1)},
                                         {"stopOnFeasible", boolean(false)}});
    std::vector<std::tuple<WorkerSeed, double, std::vector<Branches>>> calls;
    std::vector<std::vector<double>> events;
    double now = 0.;
    const Phase phase = [&](const Problem&, const std::vector<double>& yaw, const std::vector<Branches>& pattern,
                            double seconds, bool,
                            const std::function<bool(const std::vector<double>&)>& consider, WorkerPhaseKind,
                            WorkerSeed seed) -> std::pair<std::vector<double>, std::string> {
        calls.emplace_back(seed, seconds, pattern);
        now += seconds;
        if (seed == WorkerSeed::fallback) consider(facings("[0, 0]"));
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const std::vector<double>&) -> std::vector<Branches> {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return {};
        },
        [&](const std::vector<double>& yaw) { events.push_back(yaw); }, [&] { return now; });
    std::vector<WorkerSeed> seeds;
    double total = 0.;
    bool free = true;
    for (const auto& [seed, seconds, pattern] : calls) {
        seeds.push_back(seed);
        total += seconds;
        free = free && pattern == std::vector<Branches>{{2, 2}, {2, 2}};
    }
    EXPECT_EQ((std::vector<WorkerSeed>{WorkerSeed::initial, WorkerSeed::fallback}), seeds);
    EXPECT_TRUE(almost_equal(total, 1.)) << total;
    EXPECT_TRUE(free);
    ASSERT_FALSE(events.empty());
    EXPECT_TRUE(json_eq(json("[0, 0]"), numbers(events.back())));
}

TEST(ContinuationTests, ARequestWithoutAWallLimitGivesEveryPhaseAnUnlimitedBudget) {
    const Object r = updated(request(), {{"threshold", integer_value(0)},
                                         {"fallbackYaw", json("[90, 90]")},
                                         {"seconds", kNull},
                                         {"stopOnFeasible", boolean(false)}});
    std::vector<std::pair<WorkerSeed, double>> calls;
    double now = 0.;
    const Phase phase = [&](const Problem&, const std::vector<double>& yaw, const std::vector<Branches>&,
                            double seconds, bool,
                            const std::function<bool(const std::vector<double>&)>&, WorkerPhaseKind,
                            WorkerSeed seed) -> std::pair<std::vector<double>, std::string> {
        calls.emplace_back(seed, seconds);
        now += 1e6;  // however long a phase takes, the next one still runs
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const std::vector<double>&) -> std::vector<Branches> {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return {};
        },
        [](const std::vector<double>&) {}, [&] { return now; });
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ((std::vector<std::pair<WorkerSeed, double>>{{WorkerSeed::initial, inf}, {WorkerSeed::fallback, inf}}), calls);
}

TEST(ContinuationTests, ZeroThresholdFailedFallbackPreservesValidIncumbent) {
    Object r = updated(request(),
                       {{"threshold", integer_value(0)}, {"yaw", json("[0, 0]")}, {"fallbackYaw", json("[90, 90]")}});
    put(r, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.1}])"));
    std::vector<std::vector<double>> events;
    const Phase phase = [](const Problem&, const std::vector<double>&, const std::vector<Branches>&, double, bool,
                           const std::function<bool(const std::vector<double>&)>&, WorkerPhaseKind,
                           WorkerSeed) -> std::pair<std::vector<double>, std::string> {
        return {facings("[180, 180]"), "Maximum_WallTime_Exceeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const std::vector<double>&) -> std::vector<Branches> {
            ADD_FAILURE() << "Threshold inference in carry-only mode";
            return {};
        },
        [&](const std::vector<double>& yaw) { events.push_back(yaw); }, monotonic);
    EXPECT_EQ(1u, events.size());
    EXPECT_TRUE(json_eq(json("[0, 0]"), numbers(events[0])));
}

TEST(ContinuationTests, ExplicitPatternIsPreserved) {
    Object r = request();
    put(r, "inertiaPattern", json("[[0, 0], [-1, 0]]"));
    std::vector<std::vector<Branches>> calls;
    const Phase phase = [&](const Problem&, const std::vector<double>& yaw, const std::vector<Branches>& pattern,
                            double, bool,
                            const std::function<bool(const std::vector<double>&)>&, WorkerPhaseKind,
                            WorkerSeed) -> std::pair<std::vector<double>, std::string> {
        calls.push_back(pattern);
        return {yaw, "Solve_Succeeded"};
    };
    run(
        prepare_problem(object(r)), phase,
        [](const std::vector<double>&) -> std::vector<Branches> {
            ADD_FAILURE() << "Explicit pattern was reinferred";
            return {};
        },
        [](const std::vector<double>&) {}, monotonic);
    EXPECT_TRUE(json_eq(array({at(r, "inertiaPattern")}), codec::encode(calls)));
}

}  // namespace
}  // namespace pkc
