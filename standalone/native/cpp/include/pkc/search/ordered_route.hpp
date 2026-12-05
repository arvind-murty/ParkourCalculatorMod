// Run-allocation search over one scheduled route, with the services it calls (compiler, numerical solver, work budget)
// as hooks. Routes with passages, wall hits or ladder events throw Unsupported.
#pragma once

#include <string>
#include <tuple>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

#include "pkc/constraints/contacts.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/spatial/event_routes.hpp"
#include "pkc/spatial/passage.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"

namespace pkc {

// A numerical solve: (problem, seconds, stop_on_feasible, on_incumbent) -> a solve_numerical result.
using NumericalSolve =
    std::function<NumericalResult(const Problem& problem, double seconds, bool stop_on_feasible,
                                  const std::function<void(const Candidate& candidate)>& on_incumbent)>;

// The services the node solve calls back into. Empty work hooks mean no work accounting; an empty `cancelled`
// never cancels. A hook that runs out of time throws Timeout; invalid input std::invalid_argument; other failures
// std::runtime_error.
struct SolveHooks {
    std::function<Coefficients(const CoefficientRequest& request, double seconds)> compile;
    // each support's derived footprint (route_footprints), and its standing footprint
    std::function<std::vector<Region>(const std::vector<RouteBlock>& blocks, double seconds)> derive_footprints,
        derive_standing_footprints;
    // the compiler's scene check of the replayed positions, movement and ground
    std::function<SceneCheck(const CollisionScene& geometry, const SceneCheckRequest& request, double seconds)>
        check_scene;
    NumericalSolve solve;  // the numerical solve (numerics/solver.hpp)
    std::function<void()> work_check, work_accepted;  // work_accepted counts an accepted witness
    std::function<void(const Problem& problem)> work_proposal, work_before_solve;
    std::function<bool()> cancelled;

    bool is_cancelled() const { return cancelled && cancelled(); }
};

// The anchor visits a candidate check audited: the anchor the route is at and those it left.
struct VerdictVisits {
    std::int64_t version = 1;
    std::optional<std::string> current;
    std::vector<std::string> departed;
    bool valid = true;
};

// The candidate check's verdict on a solved point (search/anchors/adapter.hpp): whether it is accepted, why not, and
// what the check observed. Each check fills its own fields; `alternatives` are further branch rows to try.
// Why the anchor audit or the candidate filter rejects a candidate (the audit's three, then the filter's own).
enum class AnchorFilterReason {
    departed_owner_return,
    missing_prior_anchor,
    required_anchor_order,
    required_event_not_observed,
    spatial_goal_not_satisfied
};

// The repair loop's own reasons to set a solved point aside: its vertical schedule fails, the candidate filter
// rejects it without a reason, or its collision added an obstacle or hit an already enumerated one.
enum class RepairCheckReason { candidate_filter, enumerated_obstacle_hit, obstacle_added, vertical_schedule_mismatch };
// Why the repair loop's audit rejected a point without conflicts.
using PointRejection = std::variant<RepairCheckReason, AnchorFilterReason>;

struct FilterVerdict {
    bool accepted = false;
    std::optional<std::optional<AnchorFilterReason>> reason;
    std::optional<VerdictVisits> visits;
    std::optional<std::int64_t> reached;
    std::optional<std::vector<std::int64_t>> ticks;
    std::optional<bool> required_events_satisfied, task_satisfied;
    std::optional<GuideCommitment> guide_classification;
    std::optional<EventValidation> validation;
    std::optional<std::vector<SupportEpisode>> observed_events;
    std::optional<std::vector<std::vector<ConstraintRow>>> alternatives;
};

// A candidate check on a solved point's plan, candidate and vertical schedule, under a solve scope.
using CandidateCheck = std::function<FilterVerdict(const Plan& plan, const Candidate& candidate,
                                                   const VerticalCheck& vertical, const SolveScope& scope)>;

// A route search's witness: the cheapest allocation's candidate and the plan it solved. The repair loop adds the
// branch it solved and the checks it passed (repair.cpp enrich_point), the node solve its validation scope.
struct RouteBest {
    std::vector<std::int64_t> allocation;
    std::int64_t cost = 0;
    Candidate candidate;
    std::optional<std::string> problem_hash;  // the solved problem's hash
    Plan plan;
    std::optional<std::int64_t> ground_run_ticks;
    std::optional<Route> route;
    std::optional<SceneCheck> geometry_check;
    std::optional<std::vector<ConstraintRow>> alternative_rows;
    std::optional<std::vector<BranchChoice>> alternative_branch_choices;
    std::optional<std::string> alternative_branch_key;
    std::optional<std::vector<LegProfile>> profiles;
    std::optional<std::vector<ContactCheck>> contact_checks;
    std::optional<std::vector<Passage>> passages;
    std::optional<std::vector<CeilingEvent>> ceiling_events;
    std::optional<std::vector<GateEvent>> blockage_timeline;
    std::optional<std::vector<BlockageUsage>> blockage_usage;
    std::optional<VerticalSetup> vertical;
    std::optional<std::vector<Passage>> selected_interactions;
    std::optional<std::vector<std::vector<Passage>>> selected_interaction_alternatives;
    std::optional<FilterVerdict> corridor_check;
    std::optional<SolveScope> validation_scope;
};

enum class RunOffFailure { still_supported };

// A support or exit check a solved candidate failed: the state, the block index and the check's kind.
struct SupportFailure {
    std::int64_t state = 0, block = 0;
    std::variant<SupportKind, RunOffFailure> kind;
};

struct NumericalCallOptions {
    std::optional<double> seconds;  // null for a work-only run's unlimited budget, as on the worker wire
    bool stop_on_feasible = false;
};

enum class AttemptStatus { feasible, unknown, blocked, error, cancelled };

// One numerical call of a route search probe: the request it sent and what the solve returned.
struct NumericalDiagnostic {
    NumericalStatus status = NumericalStatus::unknown;
    NumericalTermination termination = NumericalTermination::worker_finished;
    double elapsed_seconds{};
    std::optional<std::string> error;
    std::string problem_hash;
    Problem request;
    NumericalCallOptions call_options;
    ObjectiveMode objective_mode = ObjectiveMode::configured;
    bool worker_launched = false;
    std::optional<std::string> worker_status;
    std::optional<DiagnosticBackend> backend;
    std::optional<RelaxedFallback> fallback;
    std::optional<DiskRecord> disk;
    std::optional<Confirmation> confirmation;
    std::optional<FrameEndRecord> frame_end;
    std::optional<std::vector<SupportFailure>> support_failures;  // set once a feasible answer is checked
};

enum class CertificateReason { vertical_schedule };

struct AttemptCertificate {
    CertificateReason reason = CertificateReason::vertical_schedule;  // why the allocation cannot be solved
};

// One probe of the allocation search: an allocation's stage and its outcome (feasible, unknown, blocked, error or
// cancelled). A blocked probe carries its certificate.
struct RouteAttempt {
    AttemptStatus status = AttemptStatus::unknown;
    std::vector<std::int64_t> allocation;
    ScheduleStage stage = ScheduleStage::jump;
    std::int64_t leg = 0;
    std::optional<std::string> problem_hash, error;
    std::optional<std::vector<NumericalDiagnostic>> diagnostics;
    std::optional<AttemptCertificate> certificate;
};

// A contact the repair loop's audit found the candidate breaking: the block's id, the state and why.
struct ContactConflictLog {
    std::string block;
    std::int64_t state = 0;
    ContactCheckReason reason = ContactCheckReason::earlier_floor;
};

// One contact branch the repair loop solved: its size, how its solve and audit ended, and the checks that ran on it.
struct ContactAttempt {
    std::string branch;
    NumericalStatus status = NumericalStatus::unknown;
    std::int64_t constraint_count = 0;
    std::vector<PassageKind> passage_kinds;
    std::vector<std::string> incumbent_audit_errors;
    std::vector<ContactConflictLog> conflicts;
    Termination termination = Termination::search_exhausted;  // the branch's route search's
    // Why the repair set the solved branch aside: its own check, the candidate filter's reason or the geometry check's.
    std::optional<std::variant<RepairCheckReason, AnchorFilterReason, SceneCheckReason>> reason;
    std::optional<FilterVerdict> candidate_filter;
    std::optional<SceneCheck> geometry_check;
};

// The repair's avoidance counters by name, whether its generation stopped before exhausting, and how many held
// family branches it left unsolved.
struct AvoidanceMetrics {
    bool generation_incomplete = false;
    std::int64_t held_unsolved = 0;
    OrderedMap<std::int64_t> counts;
};

// The node solve's reachability analysis: how many interaction groups its constraint generator enumerated.
struct SolveReachability {
    std::int64_t interaction_groups = 0;
};

// Whether a repair loop resumed the saved state it was given, and how much of it.
struct RepairResume {
    bool requested = false, compatible = false, exact = false;
    std::int64_t resumed_branches = 0;
};

struct RepairState;  // search/repair.hpp

enum class PolicyPurpose { anchor, node, terminal };
enum class NumericalBackend { full_strength, ipopt, relaxed, relaxed_pipeline };
enum class NodeStatus { cancelled, error, exhausted, feasible, oracle_rejected, suspended, unknown, untested };

// A solve's status as a node status of the same name.
inline NodeStatus node_status(NumericalStatus status) {
    switch (status) {
    case NumericalStatus::feasible: return NodeStatus::feasible;
    case NumericalStatus::error: return NodeStatus::error;
    case NumericalStatus::cancelled: return NodeStatus::cancelled;
    case NumericalStatus::unknown: break;
    }
    return NodeStatus::unknown;
}

// A solve's policy (search/feasibility.hpp policy_spec): what it solves for (a node, an anchor or the terminal),
// whether it stops at the first feasible seed, ranks equal costs and lets the oracle reject, and its numerical backend.
struct SolvePolicy {
    std::int64_t version = 1;
    PolicyPurpose purpose = PolicyPurpose::anchor;
    bool stop_on_feasible = false, rank_equal_cost = false, oracle_rejection = false;
    NumericalBackend numerical = NumericalBackend::ipopt;
};

// A node solve's verdict on its node (search/feasibility.hpp outcome). One the node check makes without a solve has
// only its status and model.
struct NodeFeasibility {
    std::optional<std::int64_t> version;
    NodeStatus status = NodeStatus::suspended;
    std::string model;
    std::optional<SolvePolicy> policy;
    std::optional<Termination> termination;
    std::optional<std::vector<std::string>> rejected_alternatives;
};

// A node solve's result: the route search's (its search fields), which the repair loop (its logs, saved state and
// metrics) and the node solve extend. A result the repair loop makes itself has only status, best, termination and
// the attempt logs.
struct SolveResult {
    NumericalStatus status = NumericalStatus::unknown;
    std::optional<RouteBest> best;
    std::optional<std::int64_t> lower_bound;
    std::optional<bool> minimum_proven;
    std::optional<std::vector<RouteAttempt>> unresolved;  // the unknown attempts cheaper than the best
    std::optional<std::int64_t> unknown_attempts;
    std::optional<std::vector<RouteAttempt>> attempts;
    std::optional<std::int64_t> backtracks;
    std::optional<std::vector<RouteAttempt>> unresolved_equal_cost;
    Termination termination = Termination::search_exhausted;
    std::optional<std::string> message;  // the budget that ended a repair, when it named itself (Timeout::message)
    std::optional<double> elapsed_seconds;
    std::optional<std::string> search_policy;
    std::optional<std::string> validation_level, game_replay;
    std::optional<std::int64_t> mandatory_ground_ticks;
    std::optional<std::vector<ContactAttempt>> contact_attempts;
    std::optional<std::string> error;
    std::shared_ptr<const RepairState> repair_state;  // the repair loop's state when it returned; may be null
    std::optional<AvoidanceMetrics> avoidance_metrics;
    std::optional<RepairResume> repair_resume;
    // The node solve's (engine.cpp evaluate_prepared).
    std::optional<OrderedMap<double>> timings;  // seconds by phase
    std::optional<WorkSummary> work;
    std::optional<SolveScope> solve_scope;
    std::optional<std::string> solve_identity;
    std::optional<SolvePolicy> solve_policy;
    std::optional<ObjectiveMode> objective_mode;
    std::optional<NodeFeasibility> node_feasibility;
    std::optional<bool> full_scene_validated;
    std::optional<SolveReachability> reachability;
};

Value to_value(const RouteBest& best);
Value to_value(const SolveResult& result);
RouteBest route_best_from_value(const Value& value);
SolveResult solve_result_from_value(const Value& value);

struct RouteSearch {
    double seconds = 60, candidate_seconds = 2;
    std::int64_t retries = 1;
    bool improve = false, rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    NumericalSolve numerical;                             // empty: hooks.solve
    std::function<void(const RouteBest& best)> on_candidate;  // may be empty
};

// The best run-tick allocation of a prepared route: each allocation's schedule solved within the search budget.
SolveResult find_route(Route route, const SolveHooks& hooks, const RouteSearch& search);

// A best candidate's rank: [ticks, objective], a maximized objective negated so that smaller ranks first.
using CandidateRank = std::tuple<std::int64_t, double>;

CandidateRank candidate_rank(const RouteBest& best, ObjectiveSense sense);
bool rank_less(const CandidateRank& a, const CandidateRank& b);
// Whether `rank` takes the ticks of `top` with an objective at most `gap` behind it.
bool within_gap(const CandidateRank& rank, const CandidateRank& top, double gap);

}  // namespace pkc
