// The field lists of the numerical problem's records, shared by their JSON conversions.
#pragma once

#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../scene/records.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"

namespace pkc::codec {

// pkc/envelopes.hpp's; here because the disk relaxation's proof is the lowest record that carries one.
template <>
struct EnumNames<ProofReason> {
    inline static constexpr std::array<std::pair<ProofReason, std::string_view>, 18> values{{
        {ProofReason::all_interaction_alternatives_excluded, "all_interaction_alternatives_excluded"},
        {ProofReason::contact_reach_contradiction, "contact_reach_contradiction"},
        {ProofReason::disk_control_relaxation_infeasible, "disk_control_relaxation_infeasible"},
        {ProofReason::entry_impossible, "entry_impossible"},
        {ProofReason::fit_position_unreachable, "fit_position_unreachable"},
        {ProofReason::guide_set_unreachable, "guide_set_unreachable"},
        {ProofReason::interaction_distance_unreachable, "interaction_distance_unreachable"},
        {ProofReason::interaction_region_unreachable, "interaction_region_unreachable"},
        {ProofReason::interaction_row_unreachable, "interaction_row_unreachable"},
        {ProofReason::interval_reach_contradiction, "interval_reach_contradiction"},
        {ProofReason::launch_support_not_left, "launch_support_not_left"},
        {ProofReason::no_program, "no_program"},
        {ProofReason::norm_reach_contradiction, "norm_reach_contradiction"},
        {ProofReason::not_ruled_out, "not_ruled_out"},
        {ProofReason::required_interaction_unreachable, "required_interaction_unreachable"},
        {ProofReason::search_policy, "search_policy"},
        {ProofReason::vertical_schedule, "vertical_schedule"},
        {ProofReason::window_outside_context, "window_outside_context"}}};
};

template <>
struct EnumNames<DiagnosticBackend> {
    inline static constexpr std::array<std::pair<DiagnosticBackend, std::string_view>, 2> values{{
        {DiagnosticBackend::clarabel, "clarabel"}, {DiagnosticBackend::ipopt, "ipopt"}}};
};

template <>
struct EnumNames<ObjectiveMode> {
    inline static constexpr std::array<std::pair<ObjectiveMode, std::string_view>, 2> values{{
        {ObjectiveMode::configured, "configured"}, {ObjectiveMode::constant_zero, "constant_zero"}}};
};

template <>
struct EnumNames<NumericalObjectiveKind> {
    inline static constexpr std::array<std::pair<NumericalObjectiveKind, std::string_view>, 3> values{{
        {NumericalObjectiveKind::position, "POSITION"}, {NumericalObjectiveKind::motion, "MOTION"},
        {NumericalObjectiveKind::coast, "COAST"}}};
};

template <>
struct EnumNames<WorkerPhaseKind> {
    inline static constexpr std::array<std::pair<WorkerPhaseKind, std::string_view>, 4> values{{
        {WorkerPhaseKind::carry, "carry"}, {WorkerPhaseKind::zero_events, "zero_events"},
        {WorkerPhaseKind::incumbent_polish, "incumbent_polish"}, {WorkerPhaseKind::fixed_pattern, "fixed_pattern"}}};
};

template <>
struct EnumNames<WorkerSeed> {
    inline static constexpr std::array<std::pair<WorkerSeed, std::string_view>, 2> values{{
        {WorkerSeed::initial, "initial"}, {WorkerSeed::fallback, "fallback"}}};
};

template <>
struct EnumNames<DiskOutcome> {
    inline static constexpr std::array<std::pair<DiskOutcome, std::string_view>, 3> values{{
        {DiskOutcome::feasible, "feasible"}, {DiskOutcome::limit, "limit"}, {DiskOutcome::infeasible, "infeasible"}}};
};

template <>
struct EnumNames<PostAlarmMethod> {
    inline static constexpr std::array<std::pair<PostAlarmMethod, std::string_view>, 7> values{{
        {PostAlarmMethod::none, "none"},
        {PostAlarmMethod::direct, "direct"},
        {PostAlarmMethod::push, "push"},
        {PostAlarmMethod::probe, "probe"},
        {PostAlarmMethod::quadrant, "quadrant"},
        {PostAlarmMethod::race, "race"},
        {PostAlarmMethod::decay, "decay"}}};
};

template <>
struct EnumNames<QuadrantVerdict> {
    inline static constexpr std::array<std::pair<QuadrantVerdict, std::string_view>, 2> values{{
        {QuadrantVerdict::open, "open"}, {QuadrantVerdict::infeasible, "infeasible"}}};
};

template <>
struct EnumNames<RelaxedFallback> {
    inline static constexpr std::array<std::pair<RelaxedFallback, std::string_view>, 1> values{{
        {RelaxedFallback::unsupported, "unsupported"}}};
};

template <>
struct EnumNames<NumericalTermination> {
    inline static constexpr std::array<std::pair<NumericalTermination, std::string_view>, 15> values{{
        {NumericalTermination::cancelled, "cancelled"},
        {NumericalTermination::disk_finished, "disk_finished"},
        {NumericalTermination::disk_rejected, "disk_rejected"},
        {NumericalTermination::first_feasible, "first_feasible"},
        {NumericalTermination::post_alarm_decay, "post_alarm_decay"},
        {NumericalTermination::post_alarm_none, "post_alarm_none"},
        {NumericalTermination::post_alarm_probe, "post_alarm_probe"},
        {NumericalTermination::post_alarm_push, "post_alarm_push"},
        {NumericalTermination::post_alarm_race, "post_alarm_race"},
        {NumericalTermination::protocol_error, "protocol_error"},
        {NumericalTermination::quadrant_infeasible, "quadrant_infeasible"},
        {NumericalTermination::runtime_error, "runtime_error"},
        {NumericalTermination::time_limit, "time_limit"},
        {NumericalTermination::worker_error, "worker_error"},
        {NumericalTermination::worker_finished, "worker_finished"}}};
};

template <>
struct EnumNames<NumericalStatus> {
    inline static constexpr std::array<std::pair<NumericalStatus, std::string_view>, 4> values{{
        {NumericalStatus::feasible, "feasible"},
        {NumericalStatus::unknown, "unknown"},
        {NumericalStatus::error, "error"},
        {NumericalStatus::cancelled, "cancelled"}}};
};

PKC_RECORD(NumericalObjective);
PKC_RECORD(Model);
PKC_RECORD(Problem);
PKC_RECORD(DiskObjective);
PKC_RECORD(DiskSpec);
PKC_RECORD(DiskDecision);
PKC_RECORD(DiskRecord);
PKC_RECORD(Confirmation);
PKC_RECORD(FrameEndRecord);
PKC_RECORD(WallReduction);
PKC_RECORD(WorkerPhase);
PKC_RECORD(DiskRelaxationProof);

template <class R, class V>
void describe(R& o, V& v, NumericalObjective*) {
    v.req("axis", o.axis);
    v.req("sense", o.sense);
    v.opt("customYaw", o.custom_yaw);
    v.req("tick", o.tick);
    v.req("type", o.type);
    v.opt("coast", o.coast);
    v.req("smoothLambda", o.smooth_lambda);
}

// The order analysis_model builds: the coefficients' keys, then the plan's.
template <class R, class V>
void describe(R& m, V& v, Model*) {
    v.req("magnitude", m.magnitude);
    v.req("friction", m.friction);
    v.req("base", m.base);
    v.opt("movement", m.movement);
    v.opt("vertical", m.vertical);
    v.opt("model", m.label);
    v.req("ticks", m.ticks);
    v.req("walls", m.walls);
    v.req("contacts", m.contacts);
    v.req("position", m.position);
    v.req("velocity", m.velocity);
    v.req("threshold", m.threshold);
    v.opt("ladderTicks", m.ladder_ticks);
    v.opt("inertiaPattern", m.inertia_pattern);
    v.opt("ladderPattern", m.ladder_pattern);
    v.opt("initialIntervals", m.initial_intervals);
}

// The order numerical_problem builds and prepare_problem's defaults extend.
template <class R, class V>
void describe(R& p, V& v, Problem*) {
    v.req("magnitude", p.magnitude);
    v.req("friction", p.friction);
    v.req("base", p.base);
    v.opt("movement", p.movement);
    v.opt("vertical", p.vertical);
    v.opt("model", p.label);
    v.req("version", p.version);
    v.req("ticks", p.ticks);
    v.req("position", p.position);
    v.req("velocity", p.velocity);
    v.req("yaw", p.yaw);
    v.req("threshold", p.threshold);
    v.req("walls", p.walls);
    v.req("contacts", p.contacts);
    v.req("objective", p.objective);
    v.opt("ladderTicks", p.ladder_ticks);
    v.opt("warmYaw", p.warm_yaw);
    v.req("startYaw", p.start_yaw);
    v.req("seconds", p.seconds);
    v.req("stopOnFeasible", p.stop_on_feasible);
    v.req("objectiveMode", p.objective_mode);
    v.req("maxIterations", p.max_iterations);
    v.opt("fallbackYaw", p.fallback_yaw);
    v.opt("inertiaPattern", p.inertia_pattern);
    v.opt("ladderPattern", p.ladder_pattern);
    v.opt("initialIntervals", p.initial_intervals);
}

template <class R, class V>
void describe(R& o, V& v, DiskObjective*) {
    v.req("tick", o.tick);
    v.req("axis", o.axis);
    v.req("sense", o.sense);
    v.req("customYaw", o.custom_yaw);
    v.req("type", o.type);
    v.opt("coast", o.coast);  // coast objectives only
}

template <class R, class V>
void describe(R& s, V& v, DiskSpec*) {
    v.req("ticks", s.ticks);
    v.req("position", s.position);
    v.req("velocity", s.velocity);
    v.req("magnitude", s.magnitude);
    v.req("friction", s.friction);
    v.req("version", s.version);
    v.req("rows", s.rows);
    v.req("contacts", s.contacts);
    v.req("initialIntervals", s.initial_intervals);
    v.opt("objective", s.objective);
}

template <class R, class V>
void describe(R& d, V& v, DiskDecision*) {
    v.req("status", d.status);
    v.req("outcome", d.outcome);
    v.req("controls", d.controls);
    v.req("objective", d.objective);
    v.req("iterations", d.iterations);
    v.opt("solveSeconds", d.solve_seconds);
    v.opt("assemblySeconds", d.assembly_seconds);
    v.opt("setupSeconds", d.setup_seconds);
    v.opt("message", d.message);
    v.opt("retried", d.retried);
    v.opt("cached", d.cached);
}

template <class R, class V>
void describe(R& d, V& v, DiskRecord*) {
    v.req("status", d.status);
    v.req("outcome", d.outcome);
    v.req("iterations", d.iterations);
    v.req("cached", d.cached);
    v.opt("peakRelativeDeficit", d.peak_relative_deficit);
    v.opt("peakTick", d.peak_tick);
    v.opt("alarmTicks", d.alarm_ticks);
    v.opt("objective", d.objective);
}

template <class R, class V>
void describe(R& c, V& v, Confirmation*) {
    v.req("peak", c.peak);
    v.req("tick", c.tick);
    v.req("cached", c.cached);
    v.req("diskObjective", c.disk_objective);
    v.req("ipoptObjective", c.ipopt_objective);
    v.req("gap", c.gap);
    v.req("material", c.material);
    v.opt("method", c.method);
    v.opt("pushSteps", c.push_steps);
    v.opt("probes", c.probes);
    v.opt("reversalTick", c.reversal_tick);
    v.opt("raced", c.raced);
    v.opt("quadrant", c.quadrant);
    v.opt("ipoptCalls", c.ipopt_calls);
    v.opt("clarabelSolves", c.clarabel_solves);
}

template <class R, class V>
void describe(R& f, V& v, FrameEndRecord*) {
    v.req("method", f.method);
    v.req("pushObjective", f.push_objective);
    v.req("ipoptObjective", f.ipopt_objective);
    v.req("ipoptCalls", f.ipopt_calls);
    v.req("clarabelSolves", f.clarabel_solves);
    v.req("cached", f.cached);
}

template <class R, class V>
void describe(R& w, V& v, WallReduction*) {
    v.req("original", w.original);
    v.req("retained", w.retained);
    v.req("representatives", w.representatives);
    v.req("sourceIndices", w.source_indices);
}

template <class R, class V>
void describe(R& p, V& v, WorkerPhase*) {
    v.req("type", p.type);
    v.req("status", p.status);
    v.req("iterations", p.iterations);
    v.req("seconds", p.seconds);
    v.req("zeros", p.zeros);
    v.req("survivors", p.survivors);
    v.req("kind", p.kind);
    v.req("seed", p.seed);
    v.req("ladderSaturated", p.ladder_saturated);
    v.req("capAttempt", p.cap_attempt);
    v.req("simpleBoundExtraction", p.simple_bound_extraction);
    v.req("constraintRowsBeforeExtraction", p.constraint_rows_before_extraction);
    v.req("wallReduction", p.wall_reduction);
    v.req("objectiveMode", p.objective_mode);
    v.req("stopOnFeasible", p.stop_on_feasible);
}

template <class R, class V>
void describe(R& p, V& v, DiskRelaxationProof*) {
    v.req("reason", p.reason);
    v.req("relaxation", p.relaxation);
    v.req("status", p.status);
}

}  // namespace pkc::codec
