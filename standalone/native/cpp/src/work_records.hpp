// The codec description of a work summary.
#pragma once

#include "pkc/work.hpp"
#include "codec.hpp"

namespace pkc::codec {

PKC_RECORD(WorkSummary);

template <class R, class V>
void describe(R& s, V& v, WorkSummary*) {
    v.req("uniqueCompletePrograms", s.unique_complete_programs);
    v.req("unitsByType", s.units_by_type);
    v.req("firstProposalSeconds", s.first_proposal_seconds);
    v.req("firstAcceptedSeconds", s.first_accepted_seconds);
    v.req("maxSolverCalls", s.max_solver_calls);
    v.req("termination", s.termination);
    v.extra(s.counts);
}

}  // namespace pkc::codec
