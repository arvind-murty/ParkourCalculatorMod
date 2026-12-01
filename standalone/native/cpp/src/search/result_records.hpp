// The codec descriptions of a node solve's result and its witness.
#pragma once

#include "pkc/search/ordered_route.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../scene/records.hpp"
#include "../validation/candidate_records.hpp"

namespace pkc::codec {

PKC_RECORD(RouteBest);
PKC_RECORD(SolveResult);

template <class R, class V>
void describe(R& b, V& v, RouteBest*) {
    v.req("allocation", b.allocation);
    v.req("cost", b.cost);
    v.req("candidate", b.candidate);
    v.req("problemHash", b.problem_hash);
    v.req("plan", b.plan);
    v.opt("groundRunTicks", b.ground_run_ticks);
    v.opt("route", b.route);
    v.opt("geometryCheck", b.geometry_check);
    v.opt("alternativeRows", b.alternative_rows);
    v.opt("alternativeBranchChoices", b.alternative_branch_choices);
    v.opt("alternativeBranchKey", b.alternative_branch_key);
    v.opt("profiles", b.profiles);
    v.opt("contactChecks", b.contact_checks);
    v.opt("passages", b.passages);
    v.opt("hitEvents", b.hit_events);
    v.opt("ceilingEvents", b.ceiling_events);
    v.opt("blockageTimeline", b.blockage_timeline);
    v.opt("blockageUsage", b.blockage_usage);
    v.opt("vertical", b.vertical);
    v.opt("selectedInteractions", b.selected_interactions);
    v.opt("selectedInteractionAlternatives", b.selected_interaction_alternatives);
    v.opt("corridorCheck", b.corridor_check);
    v.opt("validationScope", b.validation_scope);
}

template <class R, class V>
void describe(R& r, V& v, SolveResult*) {
    v.req("status", r.status);
    v.req("best", r.best);
    v.opt("lowerBound", r.lower_bound);
    v.opt("minimumProven", r.minimum_proven);
    v.opt("unresolved", r.unresolved);
    v.opt("unknownAttempts", r.unknown_attempts);
    v.opt("attempts", r.attempts);
    v.opt("backtracks", r.backtracks);
    v.opt("unresolvedEqualCost", r.unresolved_equal_cost);
    v.req("termination", r.termination);
    v.opt("elapsedSeconds", r.elapsed_seconds);
    v.opt("searchPolicy", r.search_policy);
    v.opt("source", r.source);
    v.opt("validationLevel", r.validation_level);
    v.opt("gameReplay", r.game_replay);
    v.opt("mandatoryGroundTicks", r.mandatory_ground_ticks);
    v.opt("contactAttempts", r.contact_attempts);
    v.opt("error", r.error);
    v.opt("repairState", r.repair_state);
    v.opt("avoidanceMetrics", r.avoidance_metrics);
    v.opt("repairResume", r.repair_resume);
    v.opt("timings", r.timings);
    v.opt("work", r.work);
    v.opt("solveScope", r.solve_scope);
    v.opt("solveIdentity", r.solve_identity);
    v.opt("solvePolicy", r.solve_policy);
    v.opt("objectiveMode", r.objective_mode);
    v.opt("nodeFeasibility", r.node_feasibility);
    v.opt("fullSceneValidated", r.full_scene_validated);
    v.opt("reachability", r.reachability);
}

}  // namespace pkc::codec
