// The contact-branch repair loop of one node solve, with its resume context and branch keys, the scene geometry
// check and the contact conflicts.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The candidate's full replay on the scene with the compiler's check_scene from `hooks`; a failed check names its first
// clip's solid (an index into `geometry`'s solids) and axis.
SceneCheck check_geometry(const CollisionScene& geometry, const Plan& plan, const Candidate& candidate,
                          const VerticalCheck& vertical, const SolveHooks& hooks, double seconds);

struct RepairScope {
    std::string solve_identity;
    SolveScope scope;
    SolvePolicy solve_policy;
    std::int64_t assembly_version = 14;
};

// The route fields a compatible repair cannot change; retimed profiles and added constraints are checked separately.
struct RepairRouteContext {
    std::int64_t version = 1;
    SceneInitial initial;
    std::vector<RouteBlock> blocks;
    InputPolicy inputs;
    std::vector<RouteKind> kinds;
    std::vector<LandingPhase> landing_phases;
    std::vector<std::optional<ContactEntry>> contact_entries;
    std::vector<std::optional<WalkOffExit>> walk_off_exits;
    std::int64_t max_total_run_ticks = 0;
    std::vector<std::array<std::int64_t, 2>> run_bounds;
    std::vector<LadderEvent> ladder_events;
    std::optional<bool> shared_movement;
    std::optional<double> physics_threshold;
};

struct RepairContextPolicy {
    std::optional<bool> stop_on_feasible;
    bool optimize_goal = false, rank_equal_cost = false, oracle_rejection = false;
};

struct RepairContextScope {
    std::optional<RepairScope> scope;
    RepairContextPolicy solve_policy;
    std::int64_t avoidance_policy = 14;
};

struct RepairContext {
    RepairRouteContext route;
    std::vector<ConstraintRow> constraints;
    std::vector<LegProfile> profiles;
    std::optional<CollisionScene> geometry;
    RepairContextScope scope;
    Objective objective;
    bool terminal_support_required = true;
    std::vector<ConstraintRow> probe_constraints;
};

struct RepairOptions {
    double seconds = 0, candidate_seconds = 0;
    std::int64_t retries = 0;
    bool improve = false, rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    bool oracle_rejection = false, climb_families = false;
    std::optional<CollisionScene> geometry;
    std::optional<std::vector<std::string>> solid_blocks;  // each solid's block
    std::optional<RepairScope> repair_scope;
    std::optional<SolveScope> validation_scope;  // the solve's scope, when it models less than the whole scene
    std::shared_ptr<const RepairState> resume_state;                // may be null
    NumericalSolve numerical, confirm;  // may be empty: the plain numerical solve, no confirmation walk
    // may be empty
    std::function<FilterVerdict(const Plan& plan, const Candidate& candidate, const VerticalCheck& vertical)>
        candidate_filter;
    std::function<void(const std::shared_ptr<const RepairState>& state)> on_progress;  // may be empty
    // Test seams: route_search replaces find_route (`confirmation` is true for the confirmation walk's call, whose
    // numerical solve is `confirm`) and vertical_check validate_vertical_schedule; empty runs the real ones.
    std::function<SolveResult(const Route& route, const SolveHooks& hooks, const RouteSearch& search,
                             bool confirmation)>
        route_search;
    std::function<VerticalCheck(const Route& route, const std::vector<LegProfile>& profiles, const Plan& plan)>
        vertical_check;
};

// The contact-branch repair of a prepared route: each branch adds rows and is solved by find_route, its points
// audited. `initial_variants` (may be null) is the caller's generator; the loop may replace it with conflict-driven
// successors, which it owns.
SolveResult solve_contact_branches(const Route& route, const std::vector<LegProfile>& profiles,
                                   const std::vector<ContactCheck>& checks,
                                   const SolveHooks& hooks, const RepairOptions& options,
                                   ConstraintVariants* initial_variants);

// A generated branch's family meta: its variant's family, switch ticks and decisions with their key.
struct BranchMeta {
    std::string family;
    std::vector<std::int64_t> switches;
    std::vector<BranchChoice> branch_choices;
    std::string branch_key;
};

// A contact branch: the rows a solve adds to the route, with its queue score, the yaw it
// warm-starts from (null: the route's own), its family meta, why it ended unresolved (`cause`) and a held branch's
// selected passages.
// Why a branch ended unresolved: its solve errored, its generator left uncertain interactions, or its route search
// (or geometry check) ended with this termination.
enum class BranchCause { solver_error, uncertain_interactions };
using UnresolvedCause = std::variant<BranchCause, Termination>;

struct RepairBranch {
    double score{};
    std::vector<ConstraintRow> rows;
    std::optional<std::vector<double>> warm_yaw;
    std::optional<BranchMeta> meta;
    std::optional<UnresolvedCause> cause;
    std::optional<std::vector<Passage>> selected;  // the passages the branch's variant selected
};

Value to_value(const RepairBranch& branch);
RepairBranch repair_branch_from_value(const Value& value);

// The key of a contact branch: the digest of its rows' distinct (leg, offset, mode, cmp, rhs), sorted.
std::string branch_key(const std::vector<ConstraintRow>& rows);

// A branch whose solve the repair loop accepted: its witness, branch family (null outside one), the alarm ticks a
// confirmation walk re-solves, and the branch itself. The walk adds its outcome: the confirmed point, or null when
// the re-solve rejected it.
struct AcceptedVariant {
    std::string branch;
    RouteBest best;
    std::optional<std::string> family;
    std::vector<std::int64_t> alarm_ticks;
    RepairBranch state;
    std::optional<std::optional<RouteBest>> confirmation;
};

Value to_value(const AcceptedVariant& variant);
AcceptedVariant accepted_variant_from_value(const Value& value);

enum class MemberStatus { held, visited, settled };

// One switch point of a family: its branches held until the climb reaches it, and its best rank once settled.
struct RepairMember {
    std::vector<std::int64_t> switches;
    MemberStatus status = MemberStatus::held;
    std::optional<CandidateRank> rank;
    std::optional<double> objective;
    std::vector<RepairBranch> held;
    std::int64_t pending = 0;
    std::vector<std::string> keys;
};

// A branch family climbed one switch tick at a time from its best point; its points in creation order.
struct RepairFamily {
    std::vector<std::shared_ptr<RepairMember>> points;
    std::optional<std::string> source;  // the branch key of the repair source that generated it; null for the main one
    bool done = false;

    RepairMember* point(const std::vector<std::int64_t>& switches) {
        for (const auto& member : points)
            if (member->switches == switches) return member.get();
        return nullptr;
    }
};

// A fixed-allocation collision repair: the branch's solve inputs and its generator's saved state.
struct RepairSource {
    Route route;
    Plan plan;
    VerticalCheck vertical;
    Candidate candidate;
    double score{};
    std::vector<ConstraintRow> rows;
    std::optional<BranchMeta> meta;
    std::shared_ptr<const ConstraintVariants::State> state;  // the generator's saved state once it started
};

// A branch whose route search finished: its status, its validation, and for one without a candidate whether the
// oracle rejected it or its attempts' certificates prove it.
enum class BranchValidation { accepted, no_candidate, not_run, rejected };

struct CompletedBranch {
    std::string branch;
    NumericalStatus status = NumericalStatus::unknown;
    // Its candidate's audit: no candidate, not run yet, accepted, or rejected (by the rejection's reason when there is
    // one).
    std::variant<BranchValidation, RepairCheckReason, AnchorFilterReason> validation_status;
    std::vector<std::string> problem_hashes;
    std::optional<bool> oracle_rejected, proven;
    std::optional<std::vector<AttemptCertificate>> certificates;
};

// The repair loop's saved state: its queue, logs and accepted results, which a later solve of the same context resumes.
struct RepairState {
    std::int64_t version = 3;
    std::optional<RepairContext> context;
    std::vector<RepairSource> repair_sources;
    OrderedMap<std::int64_t> sources_completed_metrics;
    std::vector<RepairBranch> pending, unresolved;
    std::vector<std::string> seen;
    std::optional<RepairBranch> incumbent;
    std::vector<AcceptedVariant> accepted_variants;
    OrderedMap<RepairFamily> families;
    std::optional<std::vector<AcceptedVariant>> fallback_variants;  // with equal-cost ranking
    std::optional<SolveResult> accepted_result;
    std::optional<RepairBranch> in_flight;
    std::vector<CompletedBranch> completed;
    std::optional<std::vector<double>> reference_warm_yaw;  // the first accepted yaw
    OrderedMap<std::vector<Passage>> interaction_choices;  // by branch key
    OrderedMap<std::vector<std::vector<Passage>>> interaction_alternatives;
    std::shared_ptr<const ConstraintVariants::State> constraint_generation;  // the generator's saved state
    std::optional<std::vector<std::string>> generated_branches;  // with a conflict-driven generator
    std::vector<RouteAttempt> attempt_log;
    std::vector<ContactAttempt> contact_log;
};

Value to_value(const RepairState& state);

// A decision check's held alternatives, best first.
std::vector<AcceptedVariant> node_alternatives(const std::vector<AcceptedVariant>& accepted,
                                               const std::optional<RepairBranch>& incumbent, ObjectiveSense sense);

}  // namespace pkc
