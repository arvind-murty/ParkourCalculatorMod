// The contact-branch repair loop of one node solve: a depth-first tree over the faces its branches hit.
// With its resume context, reserves and branch keys, the scene geometry check and the contact conflicts.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>

#include "pkc/constraints/variants.hpp"
#include "pkc/search/ordered_route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The candidate's geometry check on the scene's face table (`faces`, built from the collision scene `geometry`), with
// the compiler's check_scene from `hooks`; `modeled`, when not null, lists the only faces the check collides with.
Value check_geometry(const SceneGeometry& faces, const Value& geometry, const Object& plan, const Object& candidate,
                     const Object& vertical, const SolveHooks& hooks, double seconds, const Value& modeled);

struct RepairOptions {
    double seconds = 0, candidate_seconds = 0;
    std::int64_t retries = 0;
    bool rank_equal_cost = false, optimize_goal = false;
    std::optional<bool> stop_on_feasible;
    bool oracle_rejection = false, climb_families = false;
    Value geometry, solid_blocks, resume_state, repair_scope, validation_scope;  // each may be null
    NumericalSolve numerical, confirm;  // may be empty: the plain numerical solve, no confirmation walk
    std::function<Value(const Value& plan, const Value& candidate, const Value& vertical)> candidate_filter;  // may be empty
    std::function<void(const Value& state)> on_progress;  // may be empty
    // Test seams: route_search replaces find_route (`confirmation` is true for the confirmation walk's call, whose
    // numerical solve is `confirm`) and vertical_check validate_vertical_schedule; empty runs the real ones.
    std::function<Value(const Value& request, const SolveHooks& hooks, const RouteSearch& search, bool confirmation)>
        route_search;
    std::function<Value(const Value& route, const Value& profile, const Value& plan)> vertical_check;
};

// solve_contact_branches(route, profile, checks, compiler, ...). `initial_variants` (may be null) is the caller's
// root generator; each hit point the loop expands runs a child of it (or, without one, a generator rebuilt from the
// clipped plan).
Value solve_contact_branches(const Value& route, const Value& profile, const Value& checks, const SolveHooks& hooks,
                             const RepairOptions& options, ConstraintVariants* initial_variants);

// A decision check's held alternatives, best first. `incumbent` may be null.
Array node_alternatives(const Array& accepted, const Value& incumbent, const Value& objective);

// Whether a finished repair state reserved hit points: branches that hit a face and were never expanded.
bool holds_reserves(const Value& repair_state);
// The repair state with its reserves released, for a holder once everything they wait on died: its clean points
// are cleared, so resuming it expands the best reserves.
Value released_reserves(const Value& repair_state);

// The key of a contact branch.
std::string branch_key(const Array& rows, const Array& passages, const Array& hits);

}  // namespace pkc
