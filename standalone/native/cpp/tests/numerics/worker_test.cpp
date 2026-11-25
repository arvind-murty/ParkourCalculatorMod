// tests/unit/numerics/test_worker_bounds.py: the IPOPT worker's Monitor and fixed phase (worker_internal.hpp), which
// need casadi, so they build only with pkc_numerics_worker. fixed_phase's stdout, where `send` writes, is captured as
// the Python's patched `send`.
#include <gtest/gtest.h>

#ifdef PKC_NUMERICS_WORKER
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "numerics/worker_internal.hpp"
#include "pkc/canonical.hpp"
#include "pkc/numerics/constraints.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/numerics.hpp"
#include "support/values.hpp"
#endif

namespace pkc {
namespace {

#ifdef PKC_NUMERICS_WORKER

using casadi::DM;
using casadi::SX;
using test::json;
using test::key;
using test::py_eq;

TEST(WorkerBoundTests, MonitorChecksExpressionsInsteadOfSuppliedConstraintVector) {
    const SX x = SX::sym("x", 2);
    const casadi::Function constraints("original", {x}, {SX::vertcat({x(0), pow(x(0), SX(2)) + x(1)})});
    const casadi::Function decode("yaw", {x}, {x(0)});
    std::vector<Value> seen;
    const std::function<bool(const Value&)> on_candidate = [&](const Value& y) {
        seen.push_back(y);
        return true;
    };
    const Monitor monitor(2, decode, constraints, {.2, .44}, {.2, .44}, false, on_candidate);
    // Native record(x, f) takes no supplied g (Python's [999., -999.] and [.2, .44]), so that half holds by construction.
    EXPECT_TRUE(monitor.record(DM(std::vector<double>{.2, .4}), -1.));
    EXPECT_FALSE(monitor.record(DM(std::vector<double>{.3, .4}), -2.));
    EXPECT_FALSE(monitor.record(DM(std::vector<double>{std::nan(""), .4}), -2.));
    EXPECT_EQ(1u, seen.size());
    ASSERT_TRUE(monitor.best_yaw.has_value());
    EXPECT_TRUE(py_eq(json("[0.2]"), *monitor.best_yaw));
}

TEST(WorkerBoundTests, ConstantObjectiveTieKeepsTheAcceptedPoint) {
    const SX x = SX::sym("x");
    const casadi::Function identity("identity", {x}, {x});
    const std::function<bool(const Value&)> on_candidate = [](const Value& y) { return num(items(y)[0]).value > .5; };
    const Monitor monitor(1, identity, identity, {0.}, {1.}, true, on_candidate);
    EXPECT_FALSE(monitor.record(DM(.2), 0.));
    EXPECT_TRUE(monitor.record(DM(.8), 0.));
    ASSERT_TRUE(monitor.best_yaw.has_value());
    EXPECT_TRUE(py_eq(json("[0.8]"), *monitor.best_yaw));
}

void fixed_phase_check(bool stop, bool final_only, bool pure) {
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
    const Value request = object(prepared);
    const Value original = request;
    EXPECT_FALSE(py_truthy(key(validate(request, key(request, "yaw")), "feasible")));
    std::vector<Value> candidates, phases;
    const std::function<bool(const Value&)> accept = [&](const Value& yaw) {
        const Value checked = validate(request, yaw);
        if (py_truthy(key(checked, "feasible"))) candidates.push_back(checked);
        return py_truthy(key(checked, "feasible"));
    };
    testing::internal::CaptureStdout();
    const PhaseOutcome result = fixed_phase(Problem(request), key(request, "yaw"), {{2, 2}, {2, 2}}, 3., stop, accept,
                                            "carry", "initial", {{0, 0}, {0, 0}}, 0, !final_only);
    std::istringstream sent(testing::internal::GetCapturedStdout());
    for (std::string line; std::getline(sent, line);) phases.push_back(loads(line));
    // The nlpsol inspection, through the returned cost (f at the best point): X at tick 2 is at least .08 by the walls,
    // so the configured objective (-X) is never 0 there. Weaker than Python's expression check: a nonzero constant
    // objective would also pass the configured case.
    if (pure)
        EXPECT_EQ(0.0, result.cost);
    else
        EXPECT_NE(0.0, result.cost);
    ASSERT_FALSE(candidates.empty());
    EXPECT_TRUE(py_truthy(key(validate(request, result.yaw), "feasible")));
    if (stop)
        EXPECT_EQ(std::string("User_Requested_Stop"), result.status);
    else
        EXPECT_LT(std::fabs(num(key(validate(request, result.yaw), "objective")).value - .18), 1e-6);
    ASSERT_FALSE(phases.empty());
    EXPECT_TRUE(py_truthy(key(phases[0], "simpleBoundExtraction")));
    EXPECT_TRUE(py_eq(key(request, "objectiveMode"), key(phases[0], "objectiveMode")));
    EXPECT_TRUE(py_eq(key(reduce_walls(key(request, "walls")), "audit"), key(phases[0], "wallReduction")));
    EXPECT_LT(num(key(key(phases[0], "wallReduction"), "retained")).value,
              static_cast<double>(items(key(request, "walls")).size()));
    EXPECT_TRUE(py_eq(original, request));  // Values are immutable: passes by construction
}

TEST(WorkerBoundTests, ExtractionWithMixedRowsAndOriginalRequestValidation) { fixed_phase_check(false, false, false); }

TEST(WorkerBoundTests, ExtractedFinalPointIsPreservedWithoutIterationCandidates) {
    fixed_phase_check(false, true, false);
}

TEST(WorkerBoundTests, FeasibilityEarlyStopPreservesValidatedIncumbent) { fixed_phase_check(true, false, false); }

TEST(WorkerBoundTests, ExplicitPureFeasibilityIsIndependentOfEarlyStopping) { fixed_phase_check(true, false, true); }

#else

TEST(WorkerBoundTests, NeedsTheWorker) { GTEST_SKIP() << "No pkc_numerics_worker for the native bound-extraction checks"; }

#endif

}  // namespace
}  // namespace pkc
