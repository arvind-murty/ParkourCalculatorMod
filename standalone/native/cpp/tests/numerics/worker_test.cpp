// tests/unit/numerics/test_worker_bounds.py: the fixed phase's bound extraction. The Python test called
// worker.fixed_phase in the CasADi runtime; here the real pkc_numerics_worker runs the request, whose only phase at
// threshold 0 is that same fixed phase (pattern [[2, 2]] * ticks, kind 'carry', seed 'initial', zero caps, attempt 0),
// and its protocol lines stand in for the patched `send` and the `accept` callback.
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/numerics/constraints.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/process.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}

struct Output {
    int code;
    std::vector<Value> candidates, phases;  // the worker's candidates that validate as feasible; its phase messages
    Value last_yaw = kNull, status = kNull;
};

Output run_worker(const Value& request) {
    test::TemporaryDirectory directory;
    const std::filesystem::path input = directory.path() / "request.json";
    std::ofstream(input) << dumps(request, false, true) << "\n";
    const test::Completed completed =
        test::run("/bin/sh", {"-c", "exec \"$0\" < \"$1\"", worker(), input.string()}, 15);
    Output out{completed.code, {}, {}};
    std::istringstream lines(completed.out);
    std::string line;
    while (std::getline(lines, line)) {
        const Value message = loads(line);
        const std::string& type = as_text(key(message, "type"));
        if (type == "candidate") {
            const Value checked = validate(request, key(message, "yaw"));
            if (py_truthy(key(checked, "feasible"))) out.candidates.push_back(checked);
            out.last_yaw = key(message, "yaw");
        } else if (type == "phase") {
            out.phases.push_back(message);
        } else if (type == "done") {
            out.status = key(message, "status");
        }
    }
    return out;
}

void fixed_phase(bool stop, bool pure) {
    if (!std::filesystem::exists(worker())) GTEST_SKIP() << "No pkc_numerics_worker for the native bound-extraction checks";
    Object raw = test::problem(2);
    put(raw, "velocity", json("[0.0, 0.0]"));
    put(raw, "magnitude", json("[0.1, 0.1]"));
    put(raw, "base", json("[0.0, 0.0]"));
    put(raw, "yaw", json("[90.0, 90.0]"));
    put(raw, "walls", json(R"([{"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.08}, {"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.04},
                               {"mode": "X", "t1": 2, "cmp": "GE", "rhs": 0.08}, {"mode": "X", "t1": 2, "cmp": "LE", "rhs": 0.18},
                               {"mode": "X", "t1": 2, "cmp": "LE", "rhs": 0.24}, {"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 45.0},
                               {"mode": "F", "t1": 0, "cmp": "EQ", "rhs": 45.0},
                               {"mode": "Z", "t1": 2, "t2": 0, "op": "MINUS", "cmp": "GE", "rhs": -0.3},
                               {"mode": "DXZ", "t1": 2, "t2": 0, "cmp": "GE", "rhs": -0.1},
                               {"mode": "DXZ", "t1": 2, "t2": 0, "cmp": "GE", "rhs": -0.1}])"));
    Object prepared = fields(prepare_problem(object(raw)));
    put(prepared, "stopOnFeasible", boolean(stop));
    put(prepared, "objectiveMode", text(pure ? "constant_zero" : "configured"));
    // fixed_phase's 3 s argument: the worker's only budget input is the request's seconds (the run's deadline, which its
    // one phase gets whole); the Python request's 2.0 is read by neither fixed_phase nor the validator.
    put(prepared, "seconds", real(3.0));
    const Value request = object(prepared);
    const Value original = request;
    EXPECT_FALSE(py_truthy(key(validate(request, key(request, "yaw")), "feasible")));
    // Not ported: the nlpsol inspection (a constant zero objective exactly when PURE). No protocol message reports the
    // cost (phase fields worker.cpp:386-400), and the objectiveMode check below only echoes the request.
    const Output out = run_worker(request);
    ASSERT_EQ(0, out.code);
    // fixed_phase's returned yaw (monitor.best_yaw) is not in the protocol; the last candidate message is the worker's
    // incumbent, the yaw the parent solve takes.
    ASSERT_FALSE(out.candidates.empty());
    EXPECT_TRUE(py_truthy(key(validate(request, out.last_yaw), "feasible")));
    if (stop)
        EXPECT_TRUE(py_eq(text("User_Requested_Stop"), out.status));
    else
        EXPECT_LT(std::fabs(num(key(validate(request, out.last_yaw), "objective")).value - .18), 1e-6);
    ASSERT_FALSE(out.phases.empty());
    EXPECT_TRUE(py_truthy(key(out.phases[0], "simpleBoundExtraction")));
    EXPECT_TRUE(py_eq(key(request, "objectiveMode"), key(out.phases[0], "objectiveMode")));
    EXPECT_TRUE(py_eq(key(reduce_walls(key(request, "walls")), "audit"), key(out.phases[0], "wallReduction")));
    EXPECT_LT(num(key(key(out.phases[0], "wallReduction"), "retained")).value,
              static_cast<double>(items(key(request, "walls")).size()));
    EXPECT_TRUE(py_eq(original, request));  // Values are immutable: passes by construction
}

TEST(WorkerBoundTests, ExtractionWithMixedRowsAndOriginalRequestValidation) { fixed_phase(false, false); }

TEST(WorkerBoundTests, FeasibilityEarlyStopPreservesValidatedIncumbent) { fixed_phase(true, false); }

TEST(WorkerBoundTests, ExplicitPureFeasibilityIsIndependentOfEarlyStopping) { fixed_phase(true, true); }

}  // namespace
}  // namespace pkc
