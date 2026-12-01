// One node solve after the gate's preparation, from its solve scope on, for routes the repair loop covers (no
// passages, wall hits or ladder events). The gate, the adapter's candidate check, the relaxed dispatch and the work
// budget come in as EvaluateHooks, which the solve entry (search/application.hpp) fills.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

class ConstraintVariants;

struct EvaluateHooks {
    SolveHooks solve;                   // compiler, numerical solve, the node's ScopedWork, cancellation
    NumericalSolve numerical, confirm;  // RelaxedDispatch.solve and .confirmed; empty for IPOPT
    // The gate's model analysis of the route's plan under the solve scope.
    std::function<std::shared_ptr<const GateAnalysis>(const Route& route, const Plan& plan,
                                                      const VerticalCheck& vertical, const Value& scope)>
        analyze_model;
    // the gate's reachable faces of `face` as {ticks, solids (sorted)}
    std::function<Value(const std::string& face)> reachable_faces;
    // The adapter's partial candidate check, scoped to `scope` and bound to the program
    std::function<Value(const Value& plan, const Value& candidate, const Value& vertical, const Value& scope)> candidate;
    std::function<void()> check_generation;  // the variants' cancellation, work and deadline check
    std::function<void(const std::shared_ptr<const RepairState>& state)> on_progress;  // may be empty
    std::function<void(const Value& counts)> record_counts;  // adds numerical_counts to the parent and scoped work
    std::function<void(const Value& best)> accepted;  // the parent work's accepted
    std::function<Value()> work_summary;               // the scoped work's local summary
    // Test seam: sees each constraint-variant generator the node solve builds, once built; empty sees none.
    std::function<void(const ConstraintVariants& variants)> observe_variants;
    // Tests only, unset in production: sees each repair call's route, generator use, solve policy and result's best.
    std::function<void(const Value& route, bool initial_variants, const Value& solve_policy, const Value& best)>
        observe_repair;
};

struct EvaluateOptions {
    double seconds = 3, candidate_seconds = 1;
    Value supplied_scope, required_landing, final_route;  // each may be null
    Value policy;            // the validated policy (policy_spec)
    Value adapter_identity;  // the adapter's corridor JSON, or null
    bool node_query = false, climb_families = false;
    Object timings;  // the marks taken before the call; this call adds its own
};

// evaluate_program's result for a preparation's route (with any guide objective applied), profiles and vertical
// schedule.
SolveResult evaluate_prepared(const Scene& scene, const Program& program, const Route& route, const Value& profiles,
                        const VerticalCheck& vertical, const EvaluateHooks& hooks, const EvaluateOptions& options);

// The numerical counters of `diagnostics` as an ordered {counter: count}.
Value numerical_counts(const std::vector<RouteAttempt>& attempts);  // over every attempt's diagnostics

}  // namespace pkc
