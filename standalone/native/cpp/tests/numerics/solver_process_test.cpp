// tests/unit/numerics/test_solver.py: the worker process protocol of solve_numerical. A shell script in a temporary
// directory stands in for each Python worker program (`_command` patched to `python -c code`).
#include "pkc/numerics/solver.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/process.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::problem;
using test::py_eq;

const char* const kCandidateThenSleep = "echo '{\"type\":\"candidate\",\"yaw\":[0,0]}'\nexec sleep 30\n";

class Worker {
public:
    explicit Worker(const std::string& body) : path_(directory_.path() / "worker") {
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
    const Worker worker(body);
    return solve_numerical(request, seconds, stop_on_feasible, worker.path(), cancelled, on_incumbent);
}

double seconds_since(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

bool almost_equal(double a, double b) { return std::round((a - b) * 1e7) == 0; }  // assertAlmostEqual

TEST(ProcessTests, TimeoutStopsWorkerThatNeverReadsLargeRequest) {
    Object request = problem(4000);
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    const auto start = std::chrono::steady_clock::now();
    const Value result = run_worker("exec sleep 30\n", object(request), 0.1);
    EXPECT_LT(seconds_since(start), 2);
    EXPECT_TRUE(py_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(ProcessTests, ActiveCancellationDiscardsCandidate) {
    std::atomic<bool> event{false};
    std::thread timer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        event = true;
    });
    const Value result = run_worker(kCandidateThenSleep, object(problem()), 5, std::nullopt, [&] { return event.load(); });
    timer.join();
    EXPECT_TRUE(py_eq(text("cancelled"), key(result, "status")));
    EXPECT_TRUE(is_null(key(result, "candidate")));
}

TEST(ProcessTests, TimeoutRetainsValidatedIncumbent) {
    const Value result = run_worker(kCandidateThenSleep, object(problem()), 0.2);
    EXPECT_TRUE(py_eq(text("feasible"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(py_truthy(key(key(result, "candidate"), "feasible")));
    EXPECT_FALSE(is_null(key(result, "firstFeasibleSeconds")));
}

TEST(ProcessTests, WorkerSuccessDoesNotOverrideFailedFacingConstraint) {
    Object request = problem();
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    const Value result = run_worker(
        "echo '{\"type\":\"candidate\",\"yaw\":[0,0]}'\necho '{\"type\":\"done\",\"status\":\"Solve_Succeeded\"}'\n",
        object(request));
    EXPECT_TRUE(py_eq(text("unknown"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("Solve_Succeeded"), key(result, "workerStatus")));
    EXPECT_TRUE(py_eq(integer_value(1), key(key(result, "diagnostics"), "rejectedCandidates")));
}

TEST(ProcessTests, MalformedOutputAndMissingRuntimeAreErrors) {
    Object request = problem();
    put(request, "walls", json(R"([{"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 90}])"));
    Value result = run_worker("echo broken\n", object(request));
    EXPECT_TRUE(py_eq(text("error"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("protocol_error"), key(result, "termination")));
    {
        test::TemporaryDirectory directory;
        result = solve_numerical(object(request), std::nullopt, std::nullopt, (directory.path() / "missing").string(), {},
                                 {});
    }
    EXPECT_TRUE(py_eq(text("error"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("runtime_error"), key(result, "termination")));
}

TEST(ProcessTests, FirstFeasibleStopAndCallback) {
    std::vector<Value> seen;
    Object request = problem();
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.1, 0.1]"));
    put(request, "base", json("[0, 0]"));
    put(request, "yaw", json("[180, 180]"));
    put(request, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.1}])"));
    const Value result = run_worker(kCandidateThenSleep, object(request), std::nullopt, true, {},
                                    [&](const Value& c) { seen.push_back(c); });
    EXPECT_TRUE(py_eq(text("first_feasible"), key(result, "termination")));
    ASSERT_EQ(1u, seen.size());
    // seen[0]['yaw'][0] = 90: Values are immutable, so the callback's copy cannot alias the result (passes by construction).
    Array yaw = items(key(seen[0], "yaw"));
    yaw[0] = integer_value(90);
    seen[0] = object(with(fields(seen[0]), "yaw", array(yaw)));
    EXPECT_TRUE(py_eq(integer_value(0), items(key(key(result, "candidate"), "yaw")).at(0)));
}

TEST(ProcessTests, AnUnlimitedBudgetIsANullWallLimitOnTheWire) {
    // The script answers with the request's raw "seconds" JSON as the done status; solve_numerical reports a null
    // status as 'None', the Python worker's repr(None).
    const char* echo =
        "IFS= read -r line\n"
        "seconds=$(printf '%s\\n' \"$line\" | sed -e 's/.*\"seconds\": *\\([^,}]*\\).*/\\1/')\n"
        "printf '{\"type\": \"done\", \"status\": %s}\\n' \"$seconds\"\n";
    const Value result = run_worker(echo, object(problem()), std::numeric_limits<double>::infinity());
    EXPECT_TRUE(py_eq(json(R"(["worker_finished", "None"])"),
                      array({key(result, "termination"), key(result, "workerStatus")})));
}

TEST(ProcessTests, ValidSeedSurvivesTimeoutWithoutWorkerCandidates) {
    std::vector<Value> seen;
    const Value result = run_worker("exec sleep 30\n", object(problem()), 0.2, std::nullopt, {},
                                    [&](const Value& c) { seen.push_back(c); });
    EXPECT_TRUE(py_eq(text("feasible"), key(result, "status")));
    EXPECT_TRUE(py_eq(text("time_limit"), key(result, "termination")));
    EXPECT_TRUE(py_eq(json("[0, 0]"), key(key(result, "candidate"), "yaw")));
    EXPECT_EQ(1u, seen.size());
}

TEST(ProcessTests, ValidSeedSatisfiesFeasibilityWithoutStartingWorker) {
    // Popen patched to assert it is never called: the worker script leaves a marker file when it starts.
    test::TemporaryDirectory directory;
    const std::filesystem::path marker = directory.path() / "started";
    const Worker worker("touch '" + marker.string() + "'\n");
    const Value result = solve_numerical(object(problem()), std::nullopt, true, worker.path(), {}, {});
    EXPECT_FALSE(std::filesystem::exists(marker));
    EXPECT_TRUE(py_eq(text("first_feasible"), key(result, "termination")));
    EXPECT_TRUE(py_truthy(key(result, "feasible")));
}

TEST(ProcessTests, ValidSeedSurvivesRuntimeErrorAndWeakerWorkerCandidate) {
    Object request = problem();
    put(request, "velocity", json("[0, 0]"));
    put(request, "magnitude", json("[0.1, 0.1]"));
    put(request, "base", json("[0, 0]"));
    Value result = run_worker("echo '{\"type\":\"candidate\",\"yaw\":[180,180]}'\n", object(request));
    EXPECT_TRUE(almost_equal(num(key(key(result, "candidate"), "objective")).value, 0.25));
    {
        test::TemporaryDirectory directory;
        result = solve_numerical(object(request), std::nullopt, std::nullopt, (directory.path() / "missing").string(), {},
                                 {});
    }
    EXPECT_TRUE(py_truthy(key(result, "feasible")));
    EXPECT_TRUE(py_eq(text("runtime_error"), key(result, "termination")));
    EXPECT_FALSE(is_null(key(result, "error")));
}

TEST(ProcessTests, CliWritesStructuredErrorAtomically) {
    // python -m parkour_solver.cli.numerical is the native pkc_ipopt.
    test::TemporaryDirectory directory;
    const std::filesystem::path source = directory.path() / "bad.json", target = directory.path() / "result.json";
    std::ofstream(source) << "{}";
    std::vector<std::string> command = {"--input", source.string(), "--output", target.string()};
    test::Completed completed = test::run(PKC_IPOPT_BINARY, command, 5);
    EXPECT_EQ(3, completed.code);
    EXPECT_TRUE(py_eq(text("error"), key(read_json(target.string()), "status")));
    std::vector<std::string> names;
    for (const auto& p : std::filesystem::directory_iterator(directory.path())) names.push_back(p.path().filename().string());
    std::sort(names.begin(), names.end());
    EXPECT_EQ((std::vector<std::string>{"bad.json", "result.json"}), names);
    command.back() = (source / "unwritable.json").string();
    completed = test::run(PKC_IPOPT_BINARY, command, 5);
    EXPECT_EQ(3, completed.code);
    EXPECT_NE(std::string::npos, as_text(key(loads(completed.out), "error")).find("Could not write result"));
}

}  // namespace
}  // namespace pkc
