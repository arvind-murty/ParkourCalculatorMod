#include "pkc/numerics/solver.hpp"


#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/compiler.hpp"
#include "support/process.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::json_eq;

using test::read;
using test::worker;

Value solve(const Value& request, double seconds) {
    return to_value(solve_numerical(prepare_problem(request), seconds, std::nullopt, worker(), {}, {}));
}

using test::number;
bool almost_equal(double a, double b, int places) {  // equal to `places` decimal places
    return std::round((a - b) * std::pow(10., places)) == 0;
}

TEST(SolverIntegrationTests, ZeroThresholdAxisExtremumRecoversWithDeclaredFallback) {
    REQUIRE_WORKER();
    Object request = problem(4);
    put(request, "position", json("[0, 0]"));
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[1.0, 1.0, 1.0, 1.0]"));
    put(request, "base", json("[0.0, 0.0, 0.0, 0.0]"));
    put(request, "threshold", real(0.));
    put(request, "yaw", json("[0.0, 0.0, 0.0, 0.0]"));
    put(request, "fallbackYaw", json("[5.0, 5.0, 5.0, 5.0]"));
    const double extent = validate(prepare_problem(object(request)), nums(at(request, "yaw"))).objective.value;
    put(request, "walls",
        array({object({{"mode", text("X")}, {"t1", integer_value(4)}, {"cmp", text("GE")}, {"rhs", real(.2 * extent)}}),
               object({{"mode", text("X")}, {"t1", integer_value(4)}, {"cmp", text("LE")}, {"rhs", real(.5 * extent)}})}));
    const Value result = solve(object(request), 2);
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
    Array seeds;
    bool carry = true;
    for (const Value& p : items(key(result, "phases"))) {
        seeds.push_back(key(p, "seed"));
        carry = carry && as_text(key(p, "kind")) == "carry";
    }
    EXPECT_TRUE(contains(seeds, text("fallback")));
    EXPECT_TRUE(carry);
    EXPECT_TRUE(validate(prepare_problem(object(request)), nums(key(key(result, "candidate"), "yaw"))).feasible);
}

TEST(SolverIntegrationTests, KnownOptimumWithRelativePositionAndFacingRows) {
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
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")), 0.6125, 6));
    // A work-only run's request has no wall limit (`seconds` null on the wire): IPOPT stops on its iterations.
    const Value unlimited = solve(object(request), std::numeric_limits<double>::infinity());
    EXPECT_TRUE(json_eq(array({text("worker_finished"), key(result, "candidate")}),
                      array({key(unlimited, "termination"), key(unlimited, "candidate")})));
}

TEST(SolverIntegrationTests, Real11200And400WithAllRowsAndContacts) {
    REQUIRE_WORKER();
    for (const auto& [ticks, rows, contacts] : {std::tuple{200, 197, 21}, std::tuple{400, 341, 34}}) {
        SCOPED_TRACE("ticks=" + std::to_string(ticks));
        const Value request = read("real11-" + std::to_string(ticks) + ".json.gz");
        const Value result = solve(request, 10);
        EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
        EXPECT_TRUE(json_eq(integer_value(rows), key(key(result, "problem"), "constraints")));
        EXPECT_TRUE(json_eq(integer_value(contacts), key(key(result, "problem"), "contacts")));
        const Value candidate =
            to_value(validate(prepare_problem(request), nums(key(key(result, "candidate"), "yaw"))));
        EXPECT_TRUE(is_truthy(key(candidate, "feasible")));
        EXPECT_TRUE(json_eq(json("[]"), key(candidate, "missedContacts")));
        EXPECT_TRUE(json_eq(json("[]"), key(candidate, "patternMismatches")));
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

TEST(SolverIntegrationTests, InconsistentRowsReturnUnknown) {
    REQUIRE_WORKER();
    Object request = problem(1);
    put(request, "walls", json(R"([{"mode": "X", "t1": 1, "cmp": "GE", "rhs": 2},
                                   {"mode": "X", "t1": 1, "cmp": "LE", "rhs": -2}])"));
    const Value result = solve(object(request), 1);
    EXPECT_TRUE(json_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(SolverIntegrationTests, ExplicitFixedInertiaPattern) {
    REQUIRE_WORKER();
    Object request = problem();
    put(request, "velocity", json("[0.004, 0.2]"));
    put(request, "threshold", real(0.005));
    put(request, "inertiaPattern", json("[[0, 1], [0, 1]]"));
    const Value result = solve(object(request), 3);
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(json_eq(json("[]"), key(key(result, "candidate"), "patternMismatches")));
    EXPECT_TRUE(json_eq(integer_value(0), items(items(key(key(result, "candidate"), "positions"))[2])[0]));
}

TEST(SolverIntegrationTests, Real11WarmStartRecoversObjectiveAndPolishesValidSeed) {
    REQUIRE_WORKER();
    const Value original = read("real11-400.json.gz");
    const Value seeds = read("real11-400-warm-yaws.json.gz");
    for (const auto& [name, minimum, fallback] : {std::tuple{"noInertia", 691.4017, false},
                                                  std::tuple{"noInertia", 691.4017, true},
                                                  std::tuple{"inertiaIncumbent", 691.3929, false}}) {
        SCOPED_TRACE(std::string("seed=") + name + " fallback=" + (fallback ? "true" : "false"));
        Object request = with(fields(original), "yaw", key(seeds, name));
        if (fallback) put(request, "fallbackYaw", key(original, "yaw"));
        const Value result = solve(object(request), 10);
        EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
        EXPECT_GE(number(key(key(result, "candidate"), "objective")), minimum);
        const Value replay =
            to_value(validate(prepare_problem(object(request)), nums(key(key(result, "candidate"), "yaw"))));
        EXPECT_TRUE(is_truthy(key(replay, "feasible")));
        EXPECT_TRUE(json_eq(key(key(result, "candidate"), "positions"), key(replay, "positions")));
        EXPECT_TRUE(json_eq(key(key(result, "candidate"), "velocity"), key(replay, "velocity")));
        Array kinds;
        for (const Value& p : items(key(result, "phases"))) kinds.push_back(key(p, "kind"));
        EXPECT_TRUE(contains(kinds, text(std::string(name) == "inertiaIncumbent" ? "incumbent_polish" : "zero_events")));
        std::cout << "real11 warm " << name << " fallback " << (fallback ? "true" : "false") << " seconds "
                  << number(key(result, "elapsedSeconds")) << " objective " << number(key(replay, "objective"))
                  << " violation " << number(key(replay, "violation")) << "\n";
    }
}

TEST(SolverIntegrationTests, LadderBranchChangesPreserveOptimizationAndExplicitPatterns) {
    REQUIRE_WORKER();
    Object request = problem(1);
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.2]"));
    put(request, "base", json("[0]"));
    put(request, "yaw", json("[90]"));
    put(request, "ladderTicks", json("[true, true]"));
    Value result = solve(object(request), 3);
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")), 0.15000000596046448, 7));
    put(request, "ladderPattern", json("[[0, 1]]"));
    result = solve(object(request), 3);
    EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
    EXPECT_TRUE(almost_equal(number(key(key(result, "candidate"), "objective")),
                             std::sqrt(std::pow(0.2, 2) - std::pow(0.15000000596046448, 2)), 6));
}

TEST(SolverIntegrationTests, Real11LaddersAndVerticalReplay) {
    REQUIRE_WORKER();
    for (const auto& [ticks, minimum] : {std::pair{200, 737.51}, std::pair{400, 691.57}}) {
        SCOPED_TRACE("ticks=" + std::to_string(ticks));
        const Value request = read("real11-" + std::to_string(ticks) + "-ladders.json.gz");
        const Value result = solve(request, 10);
        EXPECT_TRUE(is_truthy(key(result, "feasible"))) << dumps(result, true, true);
        const Value candidate =
            to_value(validate(prepare_problem(request), nums(key(key(result, "candidate"), "yaw"))));
        EXPECT_TRUE(is_truthy(key(candidate, "feasible")));
        EXPECT_GE(number(key(candidate, "objective")), minimum);
        EXPECT_TRUE(json_eq(json("[]"), key(candidate, "verticalFailures")));
        EXPECT_TRUE(json_eq(json("[]"), key(candidate, "ladderPatternMismatches")));
        EXPECT_TRUE(json_eq(key(key(request, "vertical"), "referencePosition"), key(candidate, "y")));
        EXPECT_TRUE(json_eq(key(key(request, "vertical"), "referenceVelocity"), key(candidate, "vy")));
        const Array& ladder = items(key(request, "ladderTicks"));
        const Array& positions = items(key(candidate, "positions"));
        for (std::size_t t = 0; t + 1 < ladder.size(); ++t) {
            if (!is_truthy(ladder[t])) continue;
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

TEST(SolverIntegrationTests, CliAttachesLadderCapture) {
    REQUIRE_WORKER();
    // pkc_ipopt runs the worker beside it.
    test::TemporaryDirectory target;
    const std::string output = (target.path() / "result.json").string();
    const std::string fixtures = std::string(PKC_TEST_FIXTURES) + "/numerics/";
    const test::Completed completed =
        test::run(PKC_IPOPT_BINARY, {"--input", fixtures + "real11-200.json.gz", "--seconds", "10", "--ladder-capture",
                                     fixtures + "real11-ladder-evidence.json.gz", "--output", output},
                  15.);
    ASSERT_FALSE(completed.timed_out);
    ASSERT_EQ(0, completed.code) << completed.out << completed.err;
    const Value result = read_json(output);
    EXPECT_EQ(201u, items(key(key(result, "candidate"), "y")).size());
    EXPECT_TRUE(json_eq(json("[]"), key(key(result, "candidate"), "verticalFailures")));
}

// ---- the worker process protocol. A shell script in a temporary directory stands in for the worker.

const char* const kCandidateThenSleep = "echo '{\"type\":\"candidate\",\"yaw\":[0,0]}'\nexec sleep 30\n";

class ScriptWorker {
public:
    explicit ScriptWorker(const std::string& body) : path_(directory_.path() / "worker") {
        std::ofstream(path_) << "#!/bin/sh\n" << body;
        std::filesystem::permissions(path_, std::filesystem::perms::owner_all);
    }
    std::string path() const { return path_.string(); }

private:
    test::TemporaryDirectory directory_;
    std::filesystem::path path_;
};

Value run_worker(const std::string& body, const Value& request = object(problem()),
                 std::optional<double> seconds = std::nullopt, std::optional<bool> stop_on_feasible = std::nullopt,
                 const std::function<bool()>& cancelled = {},
                 const std::function<void(const Value&)>& on_incumbent = {}) {
    const ScriptWorker script(body);
    const auto seen = [&](const Candidate& c) {
        if (on_incumbent) on_incumbent(to_value(c));
    };
    return to_value(
        solve_numerical(prepare_problem(request), seconds, stop_on_feasible, script.path(), cancelled, seen));
}

double seconds_since(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}


TEST(WorkerProcessTests, TimeoutStopsWorkerThatNeverReadsLargeRequest) {
    Object request = problem(4000);
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    const auto start = std::chrono::steady_clock::now();
    const Value result = run_worker("exec sleep 30\n", object(request), 0.1);
    EXPECT_LT(seconds_since(start), 2);
    EXPECT_TRUE(json_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(WorkerProcessTests, ActiveCancellationDiscardsCandidate) {
    std::atomic<bool> event{false};
    std::thread timer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        event = true;
    });
    const Value result = run_worker(kCandidateThenSleep, object(problem()), 5, std::nullopt, [&] { return event.load(); });
    timer.join();
    EXPECT_TRUE(json_eq(text("cancelled"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(WorkerProcessTests, TimeoutRetainsValidatedIncumbent) {
    const Value result = run_worker(kCandidateThenSleep, object(problem()), 0.2);
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(is_truthy(key(key(result, "candidate"), "feasible")));
    EXPECT_FALSE(is_null(key(result, "firstFeasibleSeconds")));
}

TEST(WorkerProcessTests, WorkerSuccessDoesNotOverrideFailedFacingConstraint) {
    Object request = problem();
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    const Value result = run_worker(
        "echo '{\"type\":\"candidate\",\"yaw\":[0,0]}'\necho '{\"type\":\"done\",\"status\":\"Solve_Succeeded\"}'\n",
        object(request));
    EXPECT_TRUE(json_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("Solve_Succeeded"), key(result, "workerStatus")));
    EXPECT_TRUE(json_eq(integer_value(1), key(key(result, "diagnostics"), "rejectedCandidates")));
}

TEST(WorkerProcessTests, MalformedOutputAndMissingRuntimeAreErrors) {
    Object request = problem();
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    Value result = run_worker("echo broken\n", object(request));
    EXPECT_TRUE(json_eq(text("error"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("protocol_error"), key(result, "termination")));
    {
        test::TemporaryDirectory directory;
        result = to_value(solve_numerical(prepare_problem(object(request)), std::nullopt, std::nullopt,
                                          (directory.path() / "missing").string(), {}, {}));
    }
    EXPECT_TRUE(json_eq(text("error"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("runtime_error"), key(result, "termination")));
}

TEST(WorkerProcessTests, FirstFeasibleStopAndCallback) {
    std::vector<Value> seen;
    Object request = problem();
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.1, 0.1]"));
    put(request, "base", json("[0, 0]"));
    put(request, "yaw", json("[180, 180]"));
    put(request, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.1}])"));
    const Value result = run_worker(kCandidateThenSleep, object(request), std::nullopt, true, {},
                                    [&](const Value& c) { seen.push_back(c); });
    EXPECT_TRUE(json_eq(text("first_feasible"), key(result, "termination")));
    ASSERT_EQ(1u, seen.size());
    // The callback's copy is not shared with the result: changing it leaves the result as it was.
    Array yaw = items(key(seen[0], "yaw"));
    yaw[0] = integer_value(90);
    seen[0] = object(with(fields(seen[0]), "yaw", array(yaw)));
    EXPECT_TRUE(json_eq(integer_value(0), items(key(key(result, "candidate"), "yaw")).at(0)));
}

TEST(WorkerProcessTests, AnUnlimitedBudgetIsANullWallLimitOnTheWire) {
    // The script answers with the request's raw "seconds" JSON as the done status; solve_numerical reports a null
    // status as null.
    const char* echo =
        "IFS= read -r line\n"
        "seconds=$(printf '%s\\n' \"$line\" | sed -e 's/.*\"seconds\": *\\([^,}]*\\).*/\\1/')\n"
        "printf '{\"type\": \"done\", \"status\": %s}\\n' \"$seconds\"\n";
    const Value result = run_worker(echo, object(problem()), std::numeric_limits<double>::infinity());
    EXPECT_TRUE(json_eq(json(R"(["worker_finished", null])"),
                      array({key(result, "termination"), key(result, "workerStatus")})));
}

TEST(WorkerProcessTests, ValidSeedSurvivesTimeoutWithoutWorkerCandidates) {
    std::vector<Value> seen;
    const Value result = run_worker("exec sleep 30\n", object(problem()), 0.2, std::nullopt, {},
                                    [&](const Value& c) { seen.push_back(c); });
    EXPECT_TRUE(json_eq(text("feasible"), key(result, "status")));
    EXPECT_TRUE(json_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(json_eq(json("[0, 0]"), key(key(result, "candidate"), "yaw")));
    EXPECT_EQ(1u, seen.size());
}

TEST(WorkerProcessTests, ValidSeedSatisfiesFeasibilityWithoutStartingWorker) {
    // The worker is never started: workerLaunched stays false, and the worker script would leave a marker.
    test::TemporaryDirectory directory;
    const std::filesystem::path marker = directory.path() / "started";
    const ScriptWorker script("touch '" + marker.string() + "'\n");
    const Value result =
        to_value(solve_numerical(prepare_problem(object(problem())), std::nullopt, true, script.path(), {}, {}));
    EXPECT_FALSE(std::filesystem::exists(marker));
    EXPECT_FALSE(is_truthy(key(result, "workerLaunched")));
    EXPECT_TRUE(json_eq(text("first_feasible"), key(result, "termination")));
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
}

TEST(WorkerProcessTests, ValidSeedSurvivesRuntimeErrorAndWeakerWorkerCandidate) {
    Object request = problem();
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.1, 0.1]"));
    put(request, "base", json("[0, 0]"));
    Value result = run_worker("echo '{\"type\":\"candidate\",\"yaw\":[180,180]}'\n", object(request));
    EXPECT_TRUE(almost_equal(num(key(key(result, "candidate"), "objective")).value, 0.25, 7));
    {
        test::TemporaryDirectory directory;
        result = to_value(solve_numerical(prepare_problem(object(request)), std::nullopt, std::nullopt,
                                          (directory.path() / "missing").string(), {}, {}));
    }
    EXPECT_TRUE(is_truthy(key(result, "feasible")));
    EXPECT_TRUE(json_eq(text("runtime_error"), key(result, "termination")));
    EXPECT_FALSE(is_null(key(result, "error")));
}

}  // namespace
}  // namespace pkc
