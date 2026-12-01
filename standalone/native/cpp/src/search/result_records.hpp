// The codec descriptions of a node solve's result and its witness.
#pragma once

#include "pkc/search/ordered_route.hpp"
#include "../codec.hpp"
#include "../numerics/records.hpp"
#include "../program_records.hpp"
#include "../scene/records.hpp"
#include "../validation/candidate_records.hpp"

namespace pkc::codec {

PKC_RECORD(SupportFailure);
PKC_RECORD(NumericalCallOptions);
PKC_RECORD(NumericalDiagnostic);
PKC_RECORD(AttemptCertificate);
PKC_RECORD(RouteAttempt);
PKC_RECORD(RouteBest);

template <class R, class V>
void describe(R& f, V& v, SupportFailure*) {
    v.req("state", f.state);
    v.req("block", f.block);
    v.req("kind", f.kind);
}

template <class R, class V>
void describe(R& o, V& v, NumericalCallOptions*) {
    v.req("seconds", o.seconds);
    v.req("stopOnFeasible", o.stop_on_feasible);
}

template <class R, class V>
void describe(R& d, V& v, NumericalDiagnostic*) {
    v.req("status", d.status);
    v.req("termination", d.termination);
    v.req("elapsedSeconds", d.elapsed_seconds);
    v.req("error", d.error);
    v.req("problemHash", d.problem_hash);
    v.req("request", d.request);
    v.req("callOptions", d.call_options);
    v.req("objectiveMode", d.objective_mode);
    v.req("workerLaunched", d.worker_launched);
    v.req("workerStatus", d.worker_status);
    v.opt("backend", d.backend);
    v.opt("disk", d.disk);
    v.opt("confirmation", d.confirmation);
    v.opt("fallback", d.fallback);
    v.opt("frameEnd", d.frame_end);
    v.opt("supportFailures", d.support_failures);
}

template <class R, class V>
void describe(R& c, V& v, AttemptCertificate*) {
    v.req("reason", c.reason);
}

template <class R, class V>
void describe(R& a, V& v, RouteAttempt*) {
    v.req("status", a.status);
    v.opt("problemHash", a.problem_hash);
    v.opt("diagnostics", a.diagnostics);
    v.opt("certificate", a.certificate);
    v.opt("error", a.error);
    v.req("allocation", a.allocation);
    v.req("stage", a.stage);
    v.req("leg", a.leg);
}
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
