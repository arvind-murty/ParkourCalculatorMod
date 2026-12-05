#include "pkc/numerics/result.hpp"

#include "../codec.hpp"
#include "records.hpp"
#include "../validation/candidate_records.hpp"

namespace pkc::codec {

PKC_RECORD(RejectedReplay);
PKC_RECORD(NumericalDiagnostics);
PKC_RECORD(ProblemSummary);
PKC_RECORD(NumericalResult);

// The replay's verdict without the trajectory the worker's facings produced.
template <class R, class V>
void describe(R& r, V& v, RejectedReplay*) {
    auto& c = r.candidate;
    v.req("feasible", c.feasible);
    v.req("violation", c.violation);
    v.req("worstConstraint", c.worst_constraint);
    v.req("objective", c.objective);
    v.req("missedContacts", c.missed_contacts);
    v.req("wrongSideContacts", c.wrong_side_contacts);
    v.req("patternMismatches", c.pattern_mismatches);
    v.opt("movementMismatches", c.movement_mismatches);
    v.opt("ladderPatternMismatches", c.ladder_pattern_mismatches);
    v.opt("verticalFailures", c.vertical_failures);
    v.opt("resume", c.resume);
    v.opt("controls", c.controls);
    v.opt("model", c.model);
    v.opt("rawMovement", c.raw_movement);
    v.opt("movement", c.movement);
    v.opt("friction", c.friction);
}

template <class R, class V>
void describe(R& d, V& v, NumericalDiagnostics*) {
    v.req("rejectedCandidates", d.rejected_candidates);
    v.req("lastRejection", d.last_rejection);
    v.req("stderr", d.stderr_lines);
}

template <class R, class V>
void describe(R& s, V& v, ProblemSummary*) {
    v.req("ticks", s.ticks);
    v.req("constraints", s.constraints);
    v.req("contacts", s.contacts);
    v.req("threshold", s.threshold);
    v.req("objective", s.objective);
}

template <class R, class V>
void describe(R& r, V& v, NumericalResult*) {
    v.req("version", r.version);
    v.req("status", r.status);
    v.req("feasible", r.feasible);
    v.req("candidate", r.candidate);
    v.req("objectiveMode", r.objective_mode);
    v.req("problemHash", r.problem_hash);
    v.req("elapsedSeconds", r.elapsed_seconds);
    v.req("firstFeasibleSeconds", r.first_feasible_seconds);
    v.req("problem", r.problem);
    v.req("termination", r.termination);
    v.req("workerStatus", r.worker_status);
    v.req("workerLaunched", r.worker_launched);
    v.req("error", r.error);
    v.req("tolerance", r.tolerance);
    v.req("phases", r.phases);
    v.opt("backend", r.backend);
    v.opt("disk", r.disk);
    v.req("diagnostics", r.diagnostics);
    v.opt("confirmation", r.confirmation);
    v.opt("frameEnd", r.frame_end);
    v.opt("fallback", r.fallback);
}

}  // namespace pkc::codec

namespace pkc {

ProblemSummary problem_summary(const Problem& problem) {
    return {problem.ticks, static_cast<std::int64_t>(problem.walls.size()),
            static_cast<std::int64_t>(problem.contacts.size()), problem.threshold, problem.objective};
}

Value to_value(const NumericalResult& result) { return codec::encode(result); }
NumericalResult numerical_result_from_value(const Value& value) {
    return codec::from_value<NumericalResult>(value, "result");
}

IpoptOutcome ipopt_outcome(std::string_view status) {
    if (status == "Solve_Succeeded" || status == "Solved_To_Acceptable_Level") return IpoptOutcome::succeeded;
    if (status == kIpoptStopped) return IpoptOutcome::stopped;
    if (status == "Infeasible_Problem_Detected" || status == "Search_Direction_Becomes_Too_Small" ||
        status == "Restoration_Failed")
        return IpoptOutcome::gave_up;
    return IpoptOutcome::unfinished;
}

}  // namespace pkc
