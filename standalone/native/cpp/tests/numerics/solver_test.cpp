#include "pkc/numerics/solver.hpp"

#include <sys/wait.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <iostream>
#include <string>
#include <tuple>

#include <unistd.h>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value read(const std::string& name) { return test::fixture("numerics/" + name); }

Array repeated(std::int64_t n, const Value& item) { return Array(static_cast<std::size_t>(n), item); }

Object problem(std::int64_t ticks = 2) {
    return {{"version", integer_value(1)},
            {"ticks", integer_value(ticks)},
            {"position", json("[0.0, 0.0]")},
            {"velocity", json("[0.1, 0.2]")},
            {"magnitude", array(repeated(ticks, real(0.0)))},
            {"friction", array(repeated(ticks, real(0.5)))},
            {"base", array(repeated(ticks, real(M_PI / 2)))},
            {"yaw", array(repeated(ticks, real(0.0)))},
            {"threshold", real(0.0)},
            {"contacts", json("[]")},
            {"walls", json("[]")},
            {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(ticks)}})},
            {"seconds", real(2.0)}};
}

std::filesystem::path build_dir() {
    return std::filesystem::path(executable_path("")).parent_path().parent_path();
}
std::string worker() { return (build_dir() / "pkc_numerics_worker").string(); }

// The IPOPT worker built beside the tests stands in for PKC_IPOPT_PYTHON: without it the tests skip.
#define REQUIRE_WORKER() \
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the IPOPT integration tests"

Value solve(const Value& request, double seconds) {
    return solve_numerical(request, seconds, std::nullopt, worker(), {}, {});
}

double number(const Value& v) { return num(v).value; }
bool almost_equal(double a, double b, int places) {  // assertAlmostEqual(a, b, places)
    return std::round((a - b) * std::pow(10., places)) == 0;
}

TEST(IntegrationTests, ZeroThresholdAxisExtremumRecoversWithDeclaredFallback) {
    REQUIRE_WORKER();
    Object request = problem(4);
    put(request, "position", json("[0, 0]"));
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[1.0, 1.0, 1.0, 1.0]"));
    put(request, "base", json("[0.0, 0.0, 0.0, 0.0]"));
    put(request, "threshold", real(0.));
    put(request, "yaw", json("[0.0, 0.0, 0.0, 0.0]"));
    put(request, "fallbackYaw", json("[5.0, 5.0, 5.0, 5.0]"));
    const double extent = number(key(validate(prepare_problem(object(request)), at(request, "yaw")), "objective"));
    put(request, "walls",
        array({object({{"mode", text("X")}, {"t1", integer_value(4)}, {"cmp", text("GE")}, {"rhs", real(.2 * extent)}}),
               object({{"mode", text("X")}, {"t1", integer_value(4)}, {"cmp", text("LE")}, {"rhs", real(.5 * extent)}})}));
    const Value result = solve(object(request), 2);
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
    Array seeds;
    bool carry = true;
    for (const Value& p : items(key(result, "phases"))) {
        seeds.push_back(key(p, "seed"));
        carry = carry && as_text(key(p, "kind")) == "carry";
    }
    EXPECT_TRUE(contains(seeds, text("fallback")));
    EXPECT_TRUE(carry);
    EXPECT_TRUE(py_truthy(key(validate(prepare_problem(object(request)), key(key(result, "candidate"), "yaw")), "feasible")));
}

TEST(IntegrationTests, KnownOptimumWithRelativePositionAndFacingRows) {
    REQUIRE_WORKER();
    Object request = problem(4);
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.1, 0.1, 0.1, 0.1]"));
    put(request, "threshold", real(0.005));
    put(request, "yaw", json("[-90, -90, -90, -90]"));
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": -90},
                                   {"mode": "F", "t1": 1, "t2": 0, "op": "MINUS", "cmp": "EQ", "rhs": 0},
                                   {"mode": "Z", "t1": 4, "t2": 0, "op": "MINUS", "cmp": "EQ", "rhs": 0}])"));
    const Value result = solve(object(request), 5);
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")), 0.6125, 6));
    // A work-only run's request has no wall limit (`seconds` null on the wire): IPOPT stops on its iterations.
    const Value unlimited = solve(object(request), std::numeric_limits<double>::infinity());
    EXPECT_TRUE(py_eq(array({text("worker_finished"), key(result, "candidate")}),
                      array({key(unlimited, "termination"), key(unlimited, "candidate")})));
}

TEST(IntegrationTests, Real11200And400WithAllRowsAndContacts) {
    REQUIRE_WORKER();
    for (const auto& [ticks, rows, contacts] : {std::tuple{200, 197, 21}, std::tuple{400, 341, 34}}) {
        SCOPED_TRACE("ticks=" + std::to_string(ticks));
        const Value request = read("real11-" + std::to_string(ticks) + ".json.gz");
        const Value result = solve(request, 10);
        EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
        EXPECT_TRUE(py_eq(integer_value(rows), key(key(result, "problem"), "constraints")));
        EXPECT_TRUE(py_eq(integer_value(contacts), key(key(result, "problem"), "contacts")));
        const Value candidate = validate(prepare_problem(request), key(key(result, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
        EXPECT_TRUE(py_eq(json("[]"), key(candidate, "missedContacts")));
        EXPECT_TRUE(py_eq(json("[]"), key(candidate, "patternMismatches")));
        EXPECT_LE(std::fabs(number(items(key(candidate, "yaw"))[187]) - 125.80603), 0.0001001);
        bool finite = true;
        for (const Value& p : items(key(candidate, "positions")))
            for (const Value& v : items(p)) finite = finite && std::isfinite(number(v));
        EXPECT_TRUE(finite);
        std::cout << "real11 " << ticks << " seconds " << number(key(result, "elapsedSeconds")) << " objective "
                  << number(key(candidate, "objective")) << " violation " << number(key(candidate, "violation"))
                  << "\n";
    }
}

TEST(IntegrationTests, InconsistentRowsReturnUnknown) {
    REQUIRE_WORKER();
    Object request = problem(1);
    put(request, "walls", json(R"([{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 2},
                                   {"mode": "X", "t1": 1, "cmp": "LE", "rhs": -2}])"));
    const Value result = solve(object(request), 1);
    EXPECT_TRUE(py_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(IntegrationTests, ExplicitFixedInertiaPattern) {
    REQUIRE_WORKER();
    Object request = problem();
    put(request, "velocity", json("[0.004, 0.2]"));
    put(request, "threshold", real(0.005));
    put(request, "inertiaPattern", json("[[0, 1], [0, 1]]"));
    const Value result = solve(object(request), 3);
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(py_eq(json("[]"), key(key(result, "candidate"), "patternMismatches")));
    EXPECT_TRUE(py_eq(integer_value(0), items(items(key(key(result, "candidate"), "positions"))[2])[0]));
}

TEST(IntegrationTests, Real11WarmStartRecoversObjectiveAndPolishesValidSeed) {
    REQUIRE_WORKER();
    const Value original = read("real11-400.json.gz");
    const Value seeds = read("real11-400-warm-yaws.json.gz");
    for (const auto& [name, minimum, fallback] : {std::tuple{"noInertia", 691.4017, false},
                                                  std::tuple{"noInertia", 691.4017, true},
                                                  std::tuple{"inertiaIncumbent", 691.3929, false}}) {
        SCOPED_TRACE(std::string("seed=") + name + " fallback=" + (fallback ? "True" : "False"));
        Object request = with(fields(original), "yaw", key(seeds, name));
        if (fallback) put(request, "fallbackYaw", key(original, "yaw"));
        const Value result = solve(object(request), 10);
        EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
        EXPECT_GE(number(key(key(result, "candidate"), "objective")), minimum);
        const Value replay = validate(prepare_problem(object(request)), key(key(result, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(replay, "feasible")));
        EXPECT_TRUE(py_eq(key(key(result, "candidate"), "positions"), key(replay, "positions")));
        EXPECT_TRUE(py_eq(key(key(result, "candidate"), "velocity"), key(replay, "velocity")));
        Array kinds;
        for (const Value& p : items(key(result, "phases"))) kinds.push_back(key(p, "kind"));
        EXPECT_TRUE(contains(kinds, text(std::string(name) == "inertiaIncumbent" ? "incumbent_polish" : "zero_events")));
        std::cout << "real11 warm " << name << " fallback " << (fallback ? "True" : "False") << " seconds "
                  << number(key(result, "elapsedSeconds")) << " objective " << number(key(replay, "objective"))
                  << " violation " << number(key(replay, "violation")) << "\n";
    }
}

TEST(IntegrationTests, LadderBranchChangesPreserveOptimizationAndExplicitPatterns) {
    REQUIRE_WORKER();
    Object request = problem(1);
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.2]"));
    put(request, "base", json("[0]"));
    put(request, "yaw", json("[90]"));
    put(request, "ladderTicks", json("[true, true]"));
    Value result = solve(object(request), 3);
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")), 0.15000000596046448, 7));
    put(request, "ladderPattern", json("[[0, 1]]"));
    result = solve(object(request), 3);
    EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")),
                             std::sqrt(std::pow(0.2, 2) - std::pow(0.15000000596046448, 2)), 6));
}

TEST(IntegrationTests, Real11LaddersAndVerticalReplay) {
    REQUIRE_WORKER();
    for (const auto& [ticks, minimum] : {std::pair{200, 737.51}, std::pair{400, 691.57}}) {
        SCOPED_TRACE("ticks=" + std::to_string(ticks));
        const Value request = read("real11-" + std::to_string(ticks) + "-ladders.json.gz");
        const Value result = solve(request, 10);
        EXPECT_TRUE(py_truthy(key(result, "feasible"))) << dumps(result, true, true);
        const Value candidate = validate(prepare_problem(request), key(key(result, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(candidate, "feasible")));
        EXPECT_GE(number(key(candidate, "objective")), minimum);
        EXPECT_TRUE(py_eq(json("[]"), key(candidate, "verticalFailures")));
        EXPECT_TRUE(py_eq(json("[]"), key(candidate, "ladderPatternMismatches")));
        EXPECT_TRUE(py_eq(key(key(request, "vertical"), "referencePosition"), key(candidate, "y")));
        EXPECT_TRUE(py_eq(key(key(request, "vertical"), "referenceVelocity"), key(candidate, "vy")));
        const Array& ladder = items(key(request, "ladderTicks"));
        const Array& positions = items(key(candidate, "positions"));
        for (std::size_t t = 0; t + 1 < ladder.size(); ++t) {
            if (!py_truthy(ladder[t])) continue;
            bool capped = true;
            for (std::size_t a = 0; a < 2; ++a)
                capped = capped && std::fabs(number(items(positions[t + 1])[a]) - number(items(positions[t])[a])) <=
                                       0.15000000596046448 + 1e-7;
            EXPECT_TRUE(capped) << "tick " << t;
        }
        std::cout << "real11 ladder " << ticks << " seconds " << number(key(result, "elapsedSeconds"))
                  << " objective " << number(key(candidate, "objective")) << " violation "
                  << number(key(candidate, "violation")) << "\n";
    }
}

TEST(IntegrationTests, CliAttachesLadderCapture) {
    REQUIRE_WORKER();
    // cli/numerical's native port is pkc_ipopt, which runs the worker beside it (no --python).
    const std::filesystem::path cli = build_dir() / "pkc_ipopt";
    if (!std::filesystem::exists(cli)) GTEST_SKIP() << "No pkc_ipopt beside the tests";
    const std::filesystem::path target = std::filesystem::temp_directory_path() /
                                         ("pkc-cli-" + std::to_string(::getpid()));
    std::filesystem::create_directories(target);
    const std::filesystem::path output = target / "result.json", log = target / "log.txt";
    const std::string fixtures = std::string(PKC_TEST_FIXTURES) + "/numerics/";
    const std::string command = "'" + cli.string() + "' --input '" + fixtures + "real11-200.json.gz' --seconds 10" +
                                " --ladder-capture '" + fixtures + "real11-ladder-evidence.json.gz' --output '" +
                                output.string() + "' > '" + log.string() + "' 2>&1";
    const int status = std::system(command.c_str());
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << status;
    const Value result = read_json(output.string());
    EXPECT_EQ(201u, items(key(key(result, "candidate"), "y")).size());
    EXPECT_TRUE(py_eq(json("[]"), key(key(result, "candidate"), "verticalFailures")));
    std::filesystem::remove_all(target);
}

}  // namespace
}  // namespace pkc
