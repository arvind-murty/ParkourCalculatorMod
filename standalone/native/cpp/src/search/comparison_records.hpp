// The codec descriptions of comparison labels and decisions.
#pragma once

#include "pkc/search/comparison.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ComparisonMode> {
    inline static constexpr std::array<std::pair<ComparisonMode, std::string_view>, 2> values{{
        {ComparisonMode::ordinary, "ordinary"}, {ComparisonMode::turnaround, "turnaround"}}};
};

template <>
struct EnumNames<ComparisonBasis> {
    inline static constexpr std::array<std::pair<ComparisonBasis, std::string_view>, 2> values{{
        {ComparisonBasis::anchor_arrival, "anchor_arrival"}, {ComparisonBasis::open_prefix, "open_prefix"}}};
};

template <>
struct EnumNames<ComparisonBackend> {
    inline static constexpr std::array<std::pair<ComparisonBackend, std::string_view>, 1> values{{
        {ComparisonBackend::automatic_anchor, "automatic_anchor"}}};
};

template <>
struct EnumNames<ComparisonAction> {
    inline static constexpr std::array<std::pair<ComparisonAction, std::string_view>, 6> values{{
        {ComparisonAction::keep, "keep"},
        {ComparisonAction::exclude_bound, "exclude_bound"},
        {ComparisonAction::keep_incomparable, "keep_incomparable"},
        {ComparisonAction::keep_protected, "keep_protected"},
        {ComparisonAction::keep_equal_time, "keep_equal_time"},
        {ComparisonAction::defer_preparation, "defer_preparation"}}};
};

template <>
struct EnumNames<ProtectionReason> {
    inline static constexpr std::array<std::pair<ProtectionReason, std::string_view>, 3> values{{
        {ProtectionReason::more_jump_inputs, "more_jump_inputs"},
        {ProtectionReason::fewer_run_inputs, "fewer_run_inputs"},
        {ProtectionReason::fewer_air_inputs, "fewer_air_inputs"}}};
};

template <>
struct EnumNames<CompatibilityReason> {
    inline static constexpr std::array<std::pair<CompatibilityReason, std::string_view>, 1> values{{
        {CompatibilityReason::different_or_unavailable_comparison_context,
         "different_or_unavailable_comparison_context"}}};
};

template <>
struct EnumNames<ExclusionReason> {
    inline static constexpr std::array<std::pair<ExclusionReason, std::string_view>, 8> values{{
        {ExclusionReason::accepted_program, "accepted_program"},
        {ExclusionReason::elapsed_inputs_exceed_incumbent_finish, "elapsed_inputs_exceed_incumbent_finish"},
        {ExclusionReason::frame_best_reached, "frame_best_reached"},
        {ExclusionReason::global_single_jump_latch, "global_single_jump_latch"},
        {ExclusionReason::higher_ticks_without_structural_advantage, "higher_ticks_without_structural_advantage"},
        {ExclusionReason::initial_jump_inputs, "initial_jump_inputs"},
        {ExclusionReason::optimistic_remaining_time_exceeds_incumbent,
         "optimistic_remaining_time_exceeds_incumbent"},
        {ExclusionReason::stage_policy, "stage_policy"}}};
};

PKC_RECORD(ComparisonCounts);
PKC_RECORD(RemainingFinishBound);
PKC_RECORD(ComparisonLabel);
PKC_RECORD(ComparisonDecision);

template <class R, class V>
void describe(R& c, V& v, ComparisonCounts*) {
    v.req("T", c.T);
    v.req("J", c.J);
    v.req("R", c.R);
    v.req("A", c.A);
    v.opt("start", c.start);
}

template <class R, class V>
void describe(R& b, V& v, RemainingFinishBound*) {
    v.req("ticks", b.ticks);
    v.req("proofIds", b.proof_ids);
}

template <class R, class V>
void describe(R& l, V& v, ComparisonLabel*) {
    v.req("id", l.id);
    v.req("T", l.T);
    v.req("through", l.through);
    v.req("start", l.start);
    v.req("mode", l.mode);
    v.req("J", l.J);
    v.req("R", l.R);
    v.req("A", l.A);
    v.req("tickCost", l.tick_cost);
    v.opt("comparisonContext", l.comparison_context);
    v.opt("basis", l.basis);
    v.opt("scope", l.scope);
    v.opt("milestone", l.milestone);
    v.opt("landingPhase", l.landing_phase);
    v.opt("validated", l.validated);
    v.opt("remainingFinishBound", l.remaining_finish_bound);
}

template <class R, class V>
void describe(R& d, V& v, ComparisonDecision*) {
    v.req("version", d.version);
    v.req("action", d.action);
    v.req("candidateId", d.candidate_id);
    v.req("peerId", d.peer_id);
    v.req("contextId", d.context_id);
    v.req("priorityKey", d.priority_key);
    v.req("protectionReasons", d.protection_reasons);
    v.req("peerLookupAllowed", d.peer_lookup_allowed);
    v.req("elapsedT", d.elapsed_T);
    v.opt("optimisticFinish", d.optimistic_finish);
    v.opt("incumbentT", d.incumbent_T);
    v.opt("boundProofIds", d.bound_proof_ids);
    v.opt("reason", d.reason);
    v.opt("compatibilityReason", d.compatibility_reason);
    v.opt("candidateCounts", d.candidate_counts);
    v.opt("peerCounts", d.peer_counts);
    v.opt("peerChecks", d.peer_checks);
}

}  // namespace pkc::codec
