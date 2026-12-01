#include "pkc/numerics/result.hpp"

#include "../codec.hpp"
#include "records.hpp"
#include "../validation/candidate_records.hpp"

namespace pkc::codec {

PKC_RECORD(NumericalDiagnostics);
PKC_RECORD(NumericalResult);

template <class R, class V>
void describe(R& d, V& v, NumericalDiagnostics*) {
    v.req("rejectedCandidates", d.rejected_candidates);
    v.req("lastRejection", d.last_rejection);
    v.req("stderr", d.stderr_lines);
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

Value to_value(const NumericalResult& result) { return codec::encode(result); }
NumericalResult numerical_result_from_value(const Value& value) {
    return codec::from_value<NumericalResult>(value, "result");
}

}  // namespace pkc
