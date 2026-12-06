// One node solve after the gate's preparation, from its solve scope on, for routes the repair loop covers (no
// passages, wall hits or ladder events). The gate, the adapter's candidate check, the relaxed dispatch and the work
// budget come in as EvaluateHooks, which the solve entry (search/application.hpp) fills.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "pkc/search/anchors/adapter.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/screen.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

class ConstraintVariants;

struct EvaluateHooks {
    SolveHooks solve;                   // compiler, numerical solve, the node's ScopedWork, cancellation
    NumericalSolve numerical, confirm;  // relaxed dispatch solve and confirmation; empty for IPOPT
    // The gate's model analysis of the route's plan under the solve scope.
    std::function<std::shared_ptr<const GateAnalysis>(const Route& route, const Plan& plan,
                                                      const VerticalCheck& vertical, const SolveScope& scope)>
        analyze_model;
    std::function<const FaceTable&(const std::string& face)> reachable_faces;  // the gate's table of `face`
    // The adapter's partial candidate check, scoped to `scope` and bound to the program
    CandidateCheck candidate;
    std::function<void()> check_generation;  // the variants' cancellation, work and deadline check
    std::function<void(const std::shared_ptr<const RepairState>& state)> on_progress;  // may be empty
    std::function<void(const WorkCounts& counts)> record_counts;  // adds numerical_counts to the parent and scoped work
    std::function<void()> accepted;  // the parent work's accepted
    std::function<WorkSummary()> work_summary;  // the scoped work's local summary
    // Test seam: sees each constraint-variant generator the node solve builds, once built; empty sees none.
    std::function<void(const ConstraintVariants& variants)> observe_variants;
    // Tests only, unset in production: sees each repair call's route, generator use, solve policy and result's best.
    std::function<void(const Route& route, bool initial_variants, const SolvePolicy& solve_policy,
                       const std::optional<RouteBest>& best)>
        observe_repair;
};

struct EvaluateOptions {
    double seconds = 3, candidate_seconds = 1;
    std::optional<std::string> required_landing;  // the block a leg solve must land on
    std::optional<Route> final_route;             // the witness's route a frame-end re-solve repairs
    SolvePolicy policy;      // the validated policy (policy_spec)
    std::optional<EventCorridor> adapter_identity;  // the adapter's corridor
    bool node_query = false, climb_families = false;
    OrderedMap<double> timings;  // seconds by phase: the marks taken before the call; this call adds its own
};

// evaluate_program's result for a preparation's route (with any guide objective applied), profiles and vertical
// schedule.
SolveResult evaluate_prepared(const Scene& scene, const Program& program, const Route& route,
                              const std::vector<LegProfile>& profiles, const VerticalCheck& vertical,
                              const EvaluateHooks& hooks, const EvaluateOptions& options);

// The numerical counters of `diagnostics` as an ordered {counter: count}.
WorkCounts numerical_counts(const std::vector<RouteAttempt>& attempts);  // over every attempt's diagnostics

}  // namespace pkc
