// The codec descriptions of a node solve's result: its witness, its logs and the repair loop's saved state.
#pragma once

#include "pkc/search/ordered_route.hpp"
#include "pkc/search/repair.hpp"
#include "../codec.hpp"
#include "../constraints/contact_records.hpp"
#include "../spatial/passage_records.hpp"
#include "../constraints/variant_records.hpp"
#include "../constraints/variant_state.hpp"
#include "../numerics/records.hpp"
#include "../program_records.hpp"
#include "../scene/records.hpp"
#include "../validation/candidate_records.hpp"
#include "../work_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<PolicyPurpose> {
    inline static constexpr std::array<std::pair<PolicyPurpose, std::string_view>, 3> values{{
        {PolicyPurpose::anchor, "anchor"}, {PolicyPurpose::node, "node"}, {PolicyPurpose::terminal, "terminal"}}};
};

template <>
struct EnumNames<NumericalBackend> {
    inline static constexpr std::array<std::pair<NumericalBackend, std::string_view>, 4> values{{
        {NumericalBackend::full_strength, "full_strength"},
        {NumericalBackend::ipopt, "ipopt"},
        {NumericalBackend::relaxed, "relaxed"},
        {NumericalBackend::relaxed_pipeline, "relaxed_pipeline"}}};
};

template <>
struct EnumNames<NodeStatus> {
    inline static constexpr std::array<std::pair<NodeStatus, std::string_view>, 8> values{{
        {NodeStatus::cancelled, "cancelled"},
        {NodeStatus::error, "error"},
        {NodeStatus::exhausted, "exhausted"},
        {NodeStatus::feasible, "feasible"},
        {NodeStatus::oracle_rejected, "oracle_rejected"},
        {NodeStatus::suspended, "suspended"},
        {NodeStatus::unknown, "unknown"},
        {NodeStatus::untested, "untested"}}};
};

template <>
struct EnumNames<AttemptStatus> {
    inline static constexpr std::array<std::pair<AttemptStatus, std::string_view>, 5> values{{
        {AttemptStatus::feasible, "feasible"},
        {AttemptStatus::unknown, "unknown"},
        {AttemptStatus::blocked, "blocked"},
        {AttemptStatus::error, "error"},
        {AttemptStatus::cancelled, "cancelled"}}};
};

template <>
struct EnumNames<BranchCause> {
    inline static constexpr std::array<std::pair<BranchCause, std::string_view>, 2> values{{
        {BranchCause::solver_error, "solver_error"}, {BranchCause::uncertain_interactions, "uncertain_interactions"}}};
};

template <>
struct EnumNames<MemberStatus> {
    inline static constexpr std::array<std::pair<MemberStatus, std::string_view>, 3> values{{
        {MemberStatus::held, "held"}, {MemberStatus::visited, "visited"}, {MemberStatus::settled, "settled"}}};
};

template <>
struct EnumNames<AnchorFilterReason> {
    inline static constexpr std::array<std::pair<AnchorFilterReason, std::string_view>, 5> values{{
        {AnchorFilterReason::departed_owner_return, "departed_owner_return"},
        {AnchorFilterReason::missing_prior_anchor, "missing_prior_anchor"},
        {AnchorFilterReason::required_anchor_order, "required_anchor_order"},
        {AnchorFilterReason::required_event_not_observed, "required_event_not_observed"},
        {AnchorFilterReason::spatial_goal_not_satisfied, "spatial_goal_not_satisfied"}}};
};

template <>
struct EnumNames<RepairCheckReason> {
    inline static constexpr std::array<std::pair<RepairCheckReason, std::string_view>, 4> values{{
        {RepairCheckReason::candidate_filter, "candidate_filter"},
        {RepairCheckReason::enumerated_obstacle_hit, "enumerated_obstacle_hit"},
        {RepairCheckReason::repair_hit, "repair_hit"},
        {RepairCheckReason::vertical_schedule_mismatch, "vertical_schedule_mismatch"}}};
};

template <>
struct EnumNames<CertificateReason> {
    inline static constexpr std::array<std::pair<CertificateReason, std::string_view>, 1> values{{
        {CertificateReason::vertical_schedule, "vertical_schedule"}}};
};

template <>
struct EnumNames<BranchValidation> {
    inline static constexpr std::array<std::pair<BranchValidation, std::string_view>, 4> values{{
        {BranchValidation::accepted, "accepted"},
        {BranchValidation::no_candidate, "no_candidate"},
        {BranchValidation::not_run, "not_run"},
        {BranchValidation::rejected, "rejected"}}};
};

template <>
struct EnumNames<GuideCommitment> {
    inline static constexpr std::array<std::pair<GuideCommitment, std::string_view>, 1> values{{
        {GuideCommitment::uncommitted, "uncommitted"}}};
};

template <>
struct EnumNames<EventValidation> {
    inline static constexpr std::array<std::pair<EventValidation, std::string_view>, 1> values{{
        {EventValidation::exact_node_prior_anchors_only, "exact_node_prior_anchors_only"}}};
};

PKC_RECORD(VerdictVisits);
PKC_RECORD(ObservedVisit);
PKC_RECORD(FilterVerdict);
PKC_RECORD(SupportFailure);

template <class R, class V>
void describe(R& o, V& v, ObservedVisit*) {
    v.req("tick", o.tick);
    v.req("face", o.face);
}

template <class R, class V>
void describe(R& s, V& v, VerdictVisits*) {
    v.req("version", s.version);
    v.req("current", s.current);
    v.req("departed", s.departed);
    v.req("valid", s.valid);
}

template <class R, class V>
void describe(R& f, V& v, FilterVerdict*) {
    v.req("accepted", f.accepted);
    v.opt("reason", f.reason);
    v.opt("visits", f.visits);
    v.opt("reached", f.reached);
    v.opt("ticks", f.ticks);
    v.opt("requiredEventsSatisfied", f.required_events_satisfied);
    v.opt("taskSatisfied", f.task_satisfied);
    v.opt("guideClassification", f.guide_classification);
    v.opt("validation", f.validation);
    v.opt("observedEvents", f.observed_events);
    v.opt("alternatives", f.alternatives);
}
PKC_RECORD(NumericalCallOptions);
PKC_RECORD(NumericalDiagnostic);
PKC_RECORD(AttemptCertificate);
PKC_RECORD(RouteAttempt);
PKC_RECORD(RouteBest);
PKC_RECORD(ContactConflictLog);
PKC_RECORD(ContactAttempt);
PKC_RECORD(RepairResume);
PKC_RECORD(HitPathEntry);
PKC_RECORD(BranchMeta);
PKC_RECORD(RepairBranch);
PKC_RECORD(AvoidanceMetrics);
PKC_RECORD(SolveReachability);
PKC_RECORD(AcceptedVariant);
PKC_RECORD(RepairMember);
PKC_RECORD(RepairFamily);
PKC_RECORD(HitPoint);
PKC_RECORD(RepeatedHit);
PKC_RECORD(RepairNode);
PKC_RECORD(CompletedBranch);
PKC_RECORD(RepairState);
PKC_RECORD(RepairScope);
PKC_RECORD(RepairRouteContext);
PKC_RECORD(RepairContextPolicy);
PKC_RECORD(RepairContextScope);
PKC_RECORD(RepairContext);
PKC_RECORD(SolvePolicy);

PKC_RECORD(NodeFeasibility);

template <class R, class V>
void describe(R& p, V& v, SolvePolicy*) {
    v.req("version", p.version);
    v.req("purpose", p.purpose);
    v.req("stopOnFeasible", p.stop_on_feasible);
    v.req("rankEqualCost", p.rank_equal_cost);
    v.req("oracleRejection", p.oracle_rejection);
    v.req("numerical", p.numerical);
}

template <class R, class V>
void describe(R& f, V& v, NodeFeasibility*) {
    v.opt("version", f.version);
    v.req("status", f.status);
    v.req("model", f.model);
    v.opt("policy", f.policy);
    v.opt("termination", f.termination);
    v.opt("rejectedAlternatives", f.rejected_alternatives);
}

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
}
PKC_RECORD(SolveResult);

template <class R, class V>
void describe(R& b, V& v, RouteBest*) {
    v.req("candidate", b.candidate);
    v.req("problemHash", b.problem_hash);
    v.req("plan", b.plan);
    v.opt("route", b.route);
    v.opt("geometryCheck", b.geometry_check);
    v.opt("alternativeRows", b.alternative_rows);
    v.opt("reserved", b.reserved);
    v.opt("alternativeBranchChoices", b.alternative_branch_choices);
    v.opt("alternativeBranchKey", b.alternative_branch_key);
    v.opt("profile", b.profile);
    v.opt("contactChecks", b.contact_checks);
    v.opt("passages", b.passages);
    v.opt("ceilingEvents", b.ceiling_events);
    v.opt("blockageTimeline", b.blockage_timeline);
    v.opt("blockageUsage", b.blockage_usage);
    v.opt("vertical", b.vertical);
    v.opt("selectedInteractions", b.selected_interactions);
    v.opt("selectedInteractionAlternatives", b.selected_interaction_alternatives);
    v.opt("corridorCheck", b.corridor_check);
}

template <class R, class V>
void describe(R& r, V& v, SolveResult*) {
    v.req("status", r.status);
    v.req("best", r.best);
    v.opt("unresolved", r.unresolved);
    v.opt("unknownAttempts", r.unknown_attempts);
    v.opt("attempts", r.attempts);
    v.req("termination", r.termination);
    v.opt("message", r.message);
    v.opt("elapsedSeconds", r.elapsed_seconds);
    v.opt("validationLevel", r.validation_level);
    v.opt("gameReplay", r.game_replay);
    v.opt("contactAttempts", r.contact_attempts);
    v.opt("error", r.error);
    v.opt("repairState", r.repair_state);
    v.opt("avoidanceMetrics", r.avoidance_metrics);
    v.opt("repairResume", r.repair_resume);
    v.opt("timings", r.timings);
    v.opt("work", r.work);
    v.opt("solveIdentity", r.solve_identity);
    v.opt("solvePolicy", r.solve_policy);
    v.opt("objectiveMode", r.objective_mode);
    v.opt("nodeFeasibility", r.node_feasibility);
    v.opt("reachability", r.reachability);
}

template <class R, class V>
void describe(R& c, V& v, ContactConflictLog*) {
    v.req("face", c.face);
    v.req("state", c.state);
    v.req("reason", c.reason);
}

template <class R, class V>
void describe(R& a, V& v, ContactAttempt*) {
    v.req("branch", a.branch);
    v.req("status", a.status);
    v.req("constraintCount", a.constraint_count);
    v.req("passageKinds", a.passage_kinds);
    v.req("incumbentAuditErrors", a.incumbent_audit_errors);
    v.req("conflicts", a.conflicts);
    v.req("termination", a.termination);
    v.opt("reason", a.reason);
    v.opt("candidateFilter", a.candidate_filter);
    v.opt("geometryCheck", a.geometry_check);
}

template <class R, class V>
void describe(R& r, V& v, RepairResume*) {
    v.req("requested", r.requested);
    v.req("compatible", r.compatible);
    v.req("exact", r.exact);
    v.req("resumedBranches", r.resumed_branches);
}

template <class R, class V>
void describe(R& m, V& v, AvoidanceMetrics*) {
    v.req("generationIncomplete", m.generation_incomplete);
    v.req("heldUnsolved", m.held_unsolved);
    v.req("hitPoints", m.hit_points);
    v.req("repeatedHits", m.repeated_hits);
    v.req("repairNodes", m.repair_nodes);
    v.req("reservedHits", m.reserved_hits);
    v.req("reservedAccepted", m.reserved_accepted);
    v.req("reservedChosen", m.reserved_chosen);
    v.extra(m.counts);
}

template <class R, class V>
void describe(R& r, V& v, SolveReachability*) {
    v.req("interactionGroups", r.interaction_groups);
}

template <class R, class V>
void describe(R& h, V& v, HitPathEntry*) {
    v.req("begin", h.begin);
    v.req("face", h.face);
    v.req("tick", h.tick);
    v.req("rectangle", h.rectangle);
}

template <class R, class V>
void describe(R& m, V& v, BranchMeta*) {
    v.req("family", m.family);
    v.req("switches", m.switches);
    v.req("forward", m.forward);
    v.req("branchChoices", m.branch_choices);
    v.req("branchKey", m.branch_key);
    v.req("reserve", m.reserve);
    v.req("path", m.path);
    v.req("origin", m.origin);
}

template <class R, class V>
void describe(R& b, V& v, RepairBranch*) {
    v.req("score", b.score);
    v.req("rows", b.rows);
    v.req("warmYaw", b.warm_yaw);
    v.opt("meta", b.meta);
    v.opt("cause", b.cause);
    v.opt("selected", b.selected);
}

template <class R, class V>
void describe(R& a, V& v, AcceptedVariant*) {
    v.req("branch", a.branch);
    v.req("best", a.best);
    v.req("family", a.family);
    v.req("alarmTicks", a.alarm_ticks);
    v.req("state", a.state);
    v.opt("confirmation", a.confirmation);
}

template <class R, class V>
void describe(R& m, V& v, RepairMember*) {
    v.req("switches", m.switches);
    v.req("status", m.status);
    v.req("rank", m.rank);
    v.req("objective", m.objective);
    v.req("held", m.held);
    v.req("pending", m.pending);
    v.req("keys", m.keys);
}

template <class R, class V>
void describe(R& f, V& v, RepairFamily*) {
    v.req("points", f.points);
    v.req("source", f.source);
    v.req("done", f.done);
    v.req("forward", f.forward);
}

template <class R, class V>
void describe(R& p, V& v, HitPoint*) {
    v.req("key", p.key);
    v.req("origin", p.origin);
    v.req("hit", p.hit);
    v.req("rectangle", p.rectangle);
    v.req("path", p.path);
    v.req("score", p.score);
    v.req("rows", p.rows);
    v.req("meta", p.meta);
    v.req("selected", p.selected);
    v.req("warmYaw", p.warm_yaw);
    v.req("rank", p.rank);
    v.req("reserved", p.reserved);
    v.req("serial", p.serial);
    v.opt("route", p.route);
    v.opt("plan", p.plan);
    v.opt("vertical", p.vertical);
    v.opt("candidate", p.candidate);
    v.opt("collision", p.collision);
}

template <class R, class V>
void describe(R& h, V& v, RepeatedHit*) {
    v.req("hit", h.hit);
    v.req("path", h.path);
    v.req("branch", h.branch);
}

template <class R, class V>
void describe(R& n, V& v, RepairNode*) {
    v.req("point", n.point);
    v.opt("state", n.state);
}

template <class R, class V>
void describe(R& c, V& v, CompletedBranch*) {
    v.req("branch", c.branch);
    v.req("status", c.status);
    v.req("validationStatus", c.validation_status);
    v.req("problemHashes", c.problem_hashes);
    v.opt("oracleRejected", c.oracle_rejected);
    v.opt("proven", c.proven);
    v.opt("certificates", c.certificates);
}

template <class R, class V>
void describe(R& s, V& v, RepairScope*) {
    v.req("solveIdentity", s.solve_identity);
    v.req("solvePolicy", s.solve_policy);
    v.req("assemblyVersion", s.assembly_version);
}

template <class R, class V>
void describe(R& r, V& v, RepairRouteContext*) {
    v.req("version", r.version);
    v.req("initial", r.initial);
    v.req("blocks", r.blocks);
    v.req("inputs", r.inputs);
    v.req("ladderEvents", r.ladder_events);
    v.opt("sharedMovement", r.shared_movement);
    v.opt("physicsThreshold", r.physics_threshold);
    v.opt("guidePoint", r.guide_point);
}

template <class R, class V>
void describe(R& p, V& v, RepairContextPolicy*) {
    v.req("stopOnFeasible", p.stop_on_feasible);
    v.req("optimizeGoal", p.optimize_goal);
    v.req("rankEqualCost", p.rank_equal_cost);
    v.req("oracleRejection", p.oracle_rejection);
}

template <class R, class V>
void describe(R& s, V& v, RepairContextScope*) {
    v.req("scope", s.scope);
    v.req("solvePolicy", s.solve_policy);
    v.req("avoidancePolicy", s.avoidance_policy);
}

template <class R, class V>
void describe(R& c, V& v, RepairContext*) {
    v.req("route", c.route);
    v.req("constraints", c.constraints);
    v.req("profile", c.profile);
    v.req("geometry", c.geometry);
    v.req("scope", c.scope);
    v.req("objective", c.objective);
    v.req("terminalSupportRequired", c.terminal_support_required);
    v.req("probeConstraints", c.probe_constraints);
}

template <class R, class V>
void describe(R& s, V& v, RepairState*) {
    v.req("version", s.version);
    v.req("context", s.context);
    v.req("node", s.node);
    v.req("hitPoints", s.hit_points);
    v.req("repeatedHits", s.repeated_hits);
    v.req("expansionDue", s.expansion_due);
    v.req("nodesCompletedMetrics", s.nodes_completed_metrics);
    v.req("pending", s.pending);
    v.req("unresolved", s.unresolved);
    v.req("seen", s.seen);
    v.req("incumbent", s.incumbent);
    v.req("acceptedVariants", s.accepted_variants);
    v.req("families", s.families);
    v.opt("fallbackVariants", s.fallback_variants);
    v.req("acceptedResult", s.accepted_result);
    v.req("inFlight", s.in_flight);
    v.req("completed", s.completed);
    v.req("referenceWarmYaw", s.reference_warm_yaw);
    v.req("interactionChoices", s.interaction_choices);
    v.req("interactionAlternatives", s.interaction_alternatives);
    v.opt("constraintGeneration", s.constraint_generation);
    v.req("attemptLog", s.attempt_log);
    v.req("contactLog", s.contact_log);
    v.opt("reservesReleased", s.reserves_released);
}

}  // namespace pkc::codec
