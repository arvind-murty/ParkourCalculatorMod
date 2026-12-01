// The contact-branch repair loop of one node solve, with its resume context and branch keys, the scene geometry
// check and the contact conflicts.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/program.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The candidate's geometry check on the scene, with the compiler's check_scene from `hooks`.
Value check_geometry(const Value& geometry, const Object& plan, const Object& candidate, const Object& vertical,
                     const SolveHooks& hooks, double seconds);

struct RepairOptions {
    double seconds = 0, candidate_seconds = 0;
    std::int64_t retries = 0;
    bool improve = false, rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    bool oracle_rejection = false, climb_families = false;
    Value geometry, solid_blocks, resume_state, repair_scope, validation_scope;  // each may be null
    NumericalSolve numerical, confirm;  // may be empty: the plain numerical solve, no confirmation walk
    std::function<Value(const Value& plan, const Value& candidate, const Value& vertical)> candidate_filter;  // may be empty
    std::function<void(const Value& state)> on_progress;  // may be empty
    // Test seams: route_search replaces find_route (`confirmation` is true for the confirmation walk's call, whose
    // numerical solve is `confirm`) and vertical_check validate_vertical_schedule; empty runs the real ones.
    std::function<SolveResult(const Value& request, const SolveHooks& hooks, const RouteSearch& search,
                             bool confirmation)>
        route_search;
    std::function<Value(const Value& route, const Value& profiles, const Value& plan)> vertical_check;
};

// solve_contact_branches(route, profiles, checks, compiler, ...). `initial_variants` (may be null) is the caller's
// generator; the loop may replace it with conflict-driven successors, which it owns.
SolveResult solve_contact_branches(const Value& route, const Value& profiles, const Value& checks,
                                   const SolveHooks& hooks, const RepairOptions& options,
                                   ConstraintVariants* initial_variants);

// A contact branch: the rows a solve adds to the route and the route's hits, with its queue score, the yaw it
// warm-starts from, its family meta, why it ended unresolved (`cause`) and a held branch's selected passages.
struct RepairBranch {
    Value score;
    std::vector<ConstraintRow> rows;
    Array passages, hits;
    Value warm_yaw;
    std::optional<Value> meta, cause, selected;
};

Value to_value(const RepairBranch& branch);
RepairBranch repair_branch_from_value(const Value& value);

// The key of a contact branch.
std::string branch_key(const std::vector<ConstraintRow>& rows, const Array& passages, const Array& hits);

// A branch whose solve the repair loop accepted: its witness, branch family (null outside one), the alarm ticks a
// confirmation walk re-solves, and the branch itself. The walk adds the confirmed point (a RouteBest's JSON) or
// "rejected".
struct AcceptedVariant {
    std::string branch;
    RouteBest best;
    Value family, alarm_ticks;
    RepairBranch state;
    std::optional<Value> confirmation;
};

Value to_value(const AcceptedVariant& variant);
AcceptedVariant accepted_variant_from_value(const Value& value);

// A decision check's held alternatives, best first.
std::vector<AcceptedVariant> node_alternatives(const std::vector<AcceptedVariant>& accepted,
                                               const std::optional<RepairBranch>& incumbent, const Value& objective);

}  // namespace pkc
