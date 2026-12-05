// The codec description of a work summary.
#pragma once

#include "pkc/work.hpp"
#include "codec.hpp"

namespace pkc::codec {

template <>
struct EnumNames<Termination> {
    inline static constexpr std::array<std::pair<Termination, std::string_view>, 23> values{{
        {Termination::cancelled, "cancelled"},
        {Termination::consumer_closed, "consumer_closed"},
        {Termination::constraint_generation_deadline, "constraint_generation_deadline"},
        {Termination::contact_search_exhausted, "contact_search_exhausted"},
        {Termination::deadline, "deadline"},
        {Termination::discovery_work_limit, "discovery_work_limit"},
        {Termination::error, "error"},
        {Termination::exhausted, "exhausted"},
        {Termination::first_feasible, "first_feasible"},
        {Termination::generation_suspended, "generation_suspended"},
        {Termination::geometry_check, "geometry_check"},
        {Termination::geometry_deadline, "geometry_deadline"},
        {Termination::geometry_error, "geometry_error"},
        {Termination::lower_bound_reached, "lower_bound_reached"},
        {Termination::numerical_call_limit, "numerical_call_limit"},
        {Termination::numerical_unknown, "numerical_unknown"},
        {Termination::prefix_limit, "prefix_limit"},
        {Termination::preliminary_scope_not_a_terminal_witness, "preliminary_scope_not_a_terminal_witness"},
        {Termination::running, "running"},
        {Termination::search_exhausted, "search_exhausted"},
        {Termination::suspended, "suspended"},
        {Termination::validated_incumbent, "validated_incumbent"},
        {Termination::vertical_schedule, "vertical_schedule"}}};
};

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
