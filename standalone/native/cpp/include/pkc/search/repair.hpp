// The contact-branch repair loop of one node solve: a depth-first tree over the faces its branches hit.
// With its resume context and branch keys, and the scene geometry check that finds those hits.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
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

// The candidate's full replay on the scene's face table (`faces`, built from the collision scene `geometry`) with the
// compiler's check_scene from `hooks`; `modeled`, when set, lists the only faces the check collides with. A failed
// check names its first clip's face, cover rectangle, axis, direction and position.
SceneCheck check_geometry(const SceneGeometry& faces, const CollisionScene& geometry, const Plan& plan,
                          const Candidate& candidate, const VerticalCheck& vertical, const SolveHooks& hooks,
                          double seconds);
// The first low ceiling over a normal step's, slab boost's or corner jump cancel's take-off (user: "after we get the
// solved route, we check the positions the tick before each step-up, slab-boost, and corner jump cancel"), in case
// order: an underside whose plane is at least the take-off feet and below the step face's plane, whose cover holds the
// solved take-off point (`overlaps`). Its check fails at the case's input with that underside as its clip; Minecraft's
// step rises from the take-off box, so the ceiling stops the step. None: no case takes off under a ceiling.
std::optional<SceneCheck> takeoff_ceiling(const SceneGeometry& faces, const Profile& profile,
                                          const Candidate& candidate, const VerticalCheck& vertical);
// The tops a program stands on, by state: where each landing, run tick and step starts, as its Y move comes first. A
// grounded start stands on `start_top`.
std::map<std::int64_t, const Face*> tops_stood_on(const SceneGeometry& faces, const Profile& profile, const std::string& start_top);
// The first state at which a landing, a run tick or a step stands on no part of its top (SceneGeometry::missing_floor),
// as a hit: on the low wall of the edge crossed by the tick before it when that one stood on the same top, else, for a
// player who arrives there, on the missing part itself. `tick` is the movement hit. None: every one has floor.
struct MissingFloorHit {
    std::int64_t state = 0;
    SceneCheck check;
};
std::optional<MissingFloorHit> missing_floor(const SceneGeometry& faces, const Profile& profile,
                                             const std::string& start_top, const Candidate& candidate);

struct RepairScope {
    std::string solve_identity;
    SolvePolicy solve_policy;
    std::int64_t assembly_version = 15;
};

// The route fields a compatible repair cannot change; retimed profiles and added constraints are checked separately.
struct RepairRouteContext {
    std::int64_t version = 2;
    SceneInitial initial;
    std::vector<RouteFace> faces;
    InputPolicy inputs;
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
    std::int64_t avoidance_policy = 17;
};

struct RepairContext {
    RepairRouteContext route;
    std::vector<ConstraintRow> constraints;
    RouteProfile profile;
    std::optional<CollisionScene> geometry;
    RepairContextScope scope;
    Objective objective;
    bool terminal_support_required = true;
    std::vector<ConstraintRow> probe_constraints;
};

struct HitPoint;

struct RepairOptions {
    double seconds = 0, candidate_seconds = 0;
    std::int64_t retries = 0;
    bool rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    bool oracle_rejection = false, climb_families = false;
    // Set, the ways past a hit, each as the rows it adds, in place of the generator's; none: this hit gets the generator's.
    // For a solve that only asks whether any path is clear (search/backward/list_repair): no way is left out, and hits and
    // the ways past them wait in one order, by how far their rows moved the path in all, the least first. Not with
    // climb_families, which ranks ways by the objective and keeps the best.
    std::function<std::optional<std::vector<std::vector<ConstraintRow>>>(const HitPoint& hit)> ways_past;
    // A clip the next movement repairs is accepted (its switch window reaches past the program's end): every solve but
    // the route's final arrival, with a generator (it reads the program's reach).
    bool defer_last_movement = false;
    // Set, a grounded tick that starts where its top has no floor is a hit too (missing_floor), for a program held to the
    // box around a top's rectangles: the top the program starts on. A program held to one rectangle never has one.
    std::optional<std::string> missing_floor;
    // The frame-end re-solve: the route is a chosen witness's branch, so the loop starts at it and the generator only
    // builds its hit nodes, never the program's route variants the witness already chose among.
    bool fixed_branch = false;
    std::optional<CollisionScene> geometry;
    std::shared_ptr<const SceneGeometry> faces;  // the scene's face table (geometry's solids, named)
    std::optional<RepairScope> repair_scope;
    std::shared_ptr<const RepairState> resume_state;                // may be null
    NumericalSolve numerical, confirm;  // may be empty: the plain numerical solve, no confirmation walk
    // may be empty
    std::function<FilterVerdict(const Plan& plan, const Candidate& candidate, const VerticalCheck& vertical)>
        candidate_filter;
    std::function<void(const std::shared_ptr<const RepairState>& state)> on_progress;  // may be empty
    DebugSink debug;  // the solve, confirmation, climb, walk and decision debug events; empty emits none
    // For the backward search, whose lists have an open start (search/backward/list_repair), and tests: route_search
    // replaces find_route (`confirmation` is true for the confirmation walk's call, whose numerical solve is `confirm`)
    // and vertical_check validate_vertical_schedule; empty runs the real ones.
    std::function<SolveResult(const Route& route, const SolveHooks& hooks, const RouteSearch& search,
                             bool confirmation)>
        route_search;
    std::function<VerticalCheck(const Route& route, const Profile& profile, const Plan& plan)> vertical_check;
};

// The contact-branch repair of a prepared route: each branch adds rows and is solved by find_route, its points
// audited. `initial_variants` is the caller's root generator; each hit point the loop expands runs a child of it, and
// without one a hit ends its branch unrepaired. With `options.fixed_branch` the loop starts at the route itself and
// never draws the generator's variants.
SolveResult solve_contact_branches(const Route& route, const SolveHooks& hooks, const RepairOptions& options,
                                   ConstraintVariants* initial_variants);

// One hit on a repair path: the hit face's stretch start, name and tick, and its cover rectangle.
struct HitPathEntry {
    std::int64_t begin = 0;
    std::string face;
    std::int64_t tick = 0, rectangle = 0;
};
bool operator==(const HitPathEntry& a, const HitPathEntry& b);

// A generated branch's family meta: its variant's family, switch ticks, whether its climb steps forward only, its
// decisions with their key, the hit path of its repair node and the hit point it came from (empty for the root
// generator).
struct BranchMeta {
    std::string family;
    std::vector<std::int64_t> switches;
    bool forward = false;
    std::vector<BranchChoice> branch_choices;
    std::string branch_key;
    std::vector<HitPathEntry> path;
    std::string origin;
    std::vector<TurnedSide> turned;  // the faces the path's corners turn onto
    std::vector<std::vector<ConstraintRow>> hit_rows;  // per switch tick: a climbed way past's hit-face rows there
};

// A contact branch: the rows a solve adds to the route, with its queue score, the yaw it
// warm-starts from (null: the route's own), its family meta, why it ended unresolved (`cause`) and a held branch's
// selected passages.
// Why a branch ended unresolved: its solve errored, or its route search (or geometry check) ended with this termination.
enum class BranchCause { solver_error };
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

// The key of a contact branch: the digest of its rows' distinct (t1, mode, cmp, rhs), sorted.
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

// A keep-outside row within this of binding is tight: a forward side's outcome, a climbed way past's hit-face row.
inline constexpr double kSideSlack = 1e-3;

// How far inside its bound `positions` (per state, [x, z]) keep a horizontal row; negative when they break it.
double row_slack(const ConstraintRow& row, const std::vector<std::array<double, 2>>& positions);

// Whether one of the `added` rows works against a corner, so that rounding it earlier can help: it asks the player
// beyond the hit face (`hit`, the rows holding them in front of it) or further past the corner's end than `past` does.
bool opposes_corner(const std::vector<ConstraintRow>& added, const std::vector<ConstraintRow>& hit,
                    const std::vector<ConstraintRow>& past);

// One switch point of a family: its branches held until the climb reaches it, and its best rank once settled.
struct RepairMember {
    std::vector<std::int64_t> switches;
    MemberStatus status = MemberStatus::held;
    std::optional<CandidateRank> rank;
    std::optional<double> objective;
    std::vector<std::int64_t> slack;  // the switches (by index) whose hit-face rows its best solve left slack
    // The switches whose earlier ticks the climb left untried here, and those of them already re-opened: a later hit's
    // rows can make an earlier one the better after all (RepairLoop::reopen).
    std::vector<std::int64_t> untried, reopened;
    bool failed = false;  // no branch through it is clean or still open: it takes none of the family's kept places
    std::vector<RepairBranch> held;
    std::int64_t pending = 0;
    std::vector<std::string> keys;
};

// A branch family climbed one switch tick at a time from its best point; its points in creation order.
struct RepairFamily {
    std::vector<std::shared_ptr<RepairMember>> points;
    std::optional<std::string> source;  // the key of the hit point whose repair node generated it; null for the root
    bool done = false;
    bool forward = false;  // the climb steps forward only (a way past that starts after the hit or the landing)

    RepairMember* point(const std::vector<std::int64_t>& switches) {
        for (const auto& member : points)
            if (member->switches == switches) return member.get();
        return nullptr;
    }
};

// A branch that clipped a face: a decision point may expand it into a repair node avoiding that face. Without a root
// generator it keeps the clipped solve, from which the node rebuilds its generator.
struct HitPoint {
    std::string key, origin;  // its branch key, and the hit point whose node generated it (empty for the root)
    Obstacle hit;
    std::int64_t rectangle = 0;
    std::vector<HitPathEntry> path;  // the hits from the root to this one, itself included
    double score{};
    std::vector<ConstraintRow> rows;
    std::optional<BranchMeta> meta;
    std::vector<Passage> selected;
    std::vector<double> warm_yaw;
    // The hitting branch's solved horizontal positions: its repair node measures against them (VariantInputs::reference).
    std::vector<std::array<double, 2>> positions;
    CandidateRank rank;
    std::optional<std::int64_t> serial;  // the order of its expansion; null while unexpanded
    bool dropped = false;                // a decision point dropped it unexpanded
    // The branches past its hit that have no path, by all their rows: solved without one, or ruled out before a solve.
    std::vector<std::vector<ConstraintRow>> blocked;
};

// A pruned hit: the same face, tick and cover rectangle again in one path, so the repair did not move it.
struct RepeatedHit {
    HitPathEntry hit;
    std::vector<HitPathEntry> path;
    std::string branch;
};

// The repair node running: its hit point and its generator's saved state.
struct RepairNode {
    std::int64_t point = 0;
    std::shared_ptr<const ConstraintVariants::State> state;
};

// A branch whose route search finished: its status, its validation, and for one without a candidate whether the
// oracle rejected it or its attempts' certificates prove it.
enum class BranchValidation { accepted, no_candidate, not_run, rejected };

struct CompletedBranch {
    std::string branch;               // branch_key(rows)
    std::vector<ConstraintRow> rows;  // the rows the branch adds, for reports (the key is only their digest)
    NumericalStatus status = NumericalStatus::unknown;
    // Its candidate's audit: no candidate, not run yet, accepted, or rejected (by the rejection's reason when there is
    // one).
    std::variant<BranchValidation, RepairCheckReason, AnchorFilterReason> validation_status;
    std::vector<std::string> problem_hashes;
    std::optional<bool> oracle_rejected, proven;
    std::optional<std::vector<AttemptCertificate>> certificates;
};

// What the repair loop did: its queue, tree and logs. `expansion_due`: a decision point would still expand a hit point
// or re-open a corner.
struct RepairLog {
    std::int64_t version = 9;
    std::optional<RepairNode> node;
    std::vector<HitPoint> hit_points;
    std::vector<RepeatedHit> repeated_hits;
    bool expansion_due = false;
    OrderedMap<std::int64_t> nodes_completed_metrics;
    std::vector<RepairBranch> pending, unresolved;
    std::vector<std::string> seen;
    std::optional<RepairBranch> incumbent;
    OrderedMap<RepairFamily> families;
    std::optional<RepairBranch> in_flight;
    std::vector<CompletedBranch> completed;
    std::optional<std::vector<double>> reference_warm_yaw;  // the first accepted yaw
    OrderedMap<std::vector<Passage>> interaction_choices;  // by branch key
    std::shared_ptr<const ConstraintVariants::State> constraint_generation;  // the root generator's saved state
    std::vector<RouteAttempt> attempt_log;
    std::vector<ContactAttempt> contact_log;
};

// The repair loop's saved state, which a later solve of the same context resumes: its log, that context, and its
// accepted results with their whole routes and plans.
struct RepairState : RepairLog {
    std::optional<RepairContext> context;
    std::vector<AcceptedVariant> accepted_variants;
    std::optional<SolveResult> accepted_result;
};

Value to_value(const RepairState& state);

// A decision check's other clean points, best first, without the winner: the repair's top points, queued beside it.
std::vector<AcceptedVariant> node_alternatives(const RepairState& repair, ObjectiveSense sense);

}  // namespace pkc
