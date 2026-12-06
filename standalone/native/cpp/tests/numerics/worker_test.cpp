// The IPOPT worker's Monitor and fixed phase (worker_internal.hpp), which need casadi, so they build only with
// pkc_numerics_worker. fixed_phase's stdout, where `send` writes, is captured.
#include <gtest/gtest.h>

#ifdef PKC_NUMERICS_WORKER
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "numerics/records.hpp"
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
using test::json_eq;

TEST(WorkerBoundTests, MonitorChecksExpressionsInsteadOfSuppliedConstraintVector) {
    const SX x = SX::sym("x", 2);
    const casadi::Function constraints("original", {x}, {SX::vertcat({x(0), pow(x(0), SX(2)) + x(1)})});
    const casadi::Function decode("yaw", {x}, {x(0)});
    std::vector<std::vector<double>> seen;
    const std::function<bool(const std::vector<double>&)> on_candidate = [&](const std::vector<double>& y) {
        seen.push_back(y);
        return true;
    };
    const Monitor monitor(2, decode, constraints, {.2, .44}, {.2, .44}, false, on_candidate);
    EXPECT_TRUE(monitor.record(DM(std::vector<double>{.2, .4}), -1.));
    EXPECT_FALSE(monitor.record(DM(std::vector<double>{.3, .4}), -2.));
    EXPECT_FALSE(monitor.record(DM(std::vector<double>{std::nan(""), .4}), -2.));
    EXPECT_EQ(1u, seen.size());
    ASSERT_TRUE(monitor.best_yaw.has_value());
    EXPECT_TRUE(json_eq(json("[0.2]"), numbers(*monitor.best_yaw)));
}

TEST(WorkerBoundTests, ConstantObjectiveTieKeepsTheAcceptedPoint) {
    const SX x = SX::sym("x");
    const casadi::Function identity("identity", {x}, {x});
    const std::function<bool(const std::vector<double>&)> on_candidate = [](const std::vector<double>& y) {
        return y[0] > .5;
    };
    const Monitor monitor(1, identity, identity, {0.}, {1.}, true, on_candidate);
    EXPECT_FALSE(monitor.record(DM(.2), 0.));
    EXPECT_TRUE(monitor.record(DM(.8), 0.));
    ASSERT_TRUE(monitor.best_yaw.has_value());
    EXPECT_TRUE(json_eq(json("[0.8]"), numbers(*monitor.best_yaw)));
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
    Problem prepared = prepare_problem(object(raw));
    prepared.stop_on_feasible = stop;
    prepared.objective_mode = pure ? ObjectiveMode::constant_zero : ObjectiveMode::configured;
    const Value request = to_value(prepared);
    const Value original = request;
    EXPECT_FALSE(is_truthy(key(to_value(validate(prepared, nums(key(request, "yaw")))), "feasible")));
    std::vector<Value> candidates, phases;
    const std::function<bool(const std::vector<double>&)> accept = [&](const std::vector<double>& yaw) {
        const Value checked = to_value(validate(prepared, yaw));
        if (is_truthy(key(checked, "feasible"))) candidates.push_back(checked);
        return is_truthy(key(checked, "feasible"));
    };
    testing::internal::CaptureStdout();
    const PhaseOutcome result = fixed_phase(CasadiInputs(prepared), prepared.yaw, {{2, 2}, {2, 2}}, 3., stop, accept,
                                            WorkerPhaseKind::carry, WorkerSeed::initial, {{0, 0}, {0, 0}}, 0, !final_only);
    std::istringstream sent(testing::internal::GetCapturedStdout());
    for (std::string line; std::getline(sent, line);) phases.push_back(loads(line));
    // The nlpsol inspection, through the returned cost (f at the best point): X at tick 2 is at least .08 by the walls,
    // so the configured objective (-X) is never 0 there. A nonzero constant objective would also pass the configured
    // case.
    if (pure)
        EXPECT_EQ(0.0, result.cost);
    else
        EXPECT_NE(0.0, result.cost);
    ASSERT_FALSE(candidates.empty());
    EXPECT_TRUE(is_truthy(key(to_value(validate(prepared, result.yaw)), "feasible")));
    if (stop)
        EXPECT_EQ(std::string("User_Requested_Stop"), result.status);
    else
        EXPECT_LT(std::fabs(num(key(to_value(validate(prepared, result.yaw)), "objective")) - .18), 1e-6);
    ASSERT_FALSE(phases.empty());
    EXPECT_TRUE(is_truthy(key(phases[0], "simpleBoundExtraction")));
    EXPECT_TRUE(json_eq(key(request, "objectiveMode"), key(phases[0], "objectiveMode")));
    const WallReduction reduction = reduce_walls(prepare_problem(request).walls).audit;
    EXPECT_TRUE(json_eq(codec::encode(reduction), key(phases[0], "wallReduction")));
    EXPECT_LT(num(key(key(phases[0], "wallReduction"), "retained")),
              static_cast<double>(items(key(request, "walls")).size()));
    EXPECT_TRUE(json_eq(original, request));  // Values are immutable: passes by construction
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
