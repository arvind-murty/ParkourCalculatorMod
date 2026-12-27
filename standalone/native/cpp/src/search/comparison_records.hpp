// The codec descriptions of comparison labels and exclusion reasons.
#pragma once

#include "pkc/search/comparison.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ExclusionReason> {
    inline static constexpr std::array<std::pair<ExclusionReason, std::string_view>, 7> values{{
        {ExclusionReason::elapsed_inputs_exceed_incumbent_finish, "elapsed_inputs_exceed_incumbent_finish"},
        {ExclusionReason::frame_best_reached, "frame_best_reached"},
        {ExclusionReason::global_single_jump_latch, "global_single_jump_latch"},
        {ExclusionReason::held_hop_limit, "held_hop_limit"},
        {ExclusionReason::initial_jump_inputs, "initial_jump_inputs"},
        {ExclusionReason::optimistic_remaining_time_exceeds_incumbent,
         "optimistic_remaining_time_exceeds_incumbent"},
        {ExclusionReason::stage_policy, "stage_policy"}}};
};

PKC_RECORD(ComparisonCounts);
PKC_RECORD(ComparisonLabel);

template <class R, class V>
void describe(R& c, V& v, ComparisonCounts*) {
    v.req("T", c.T);
    v.req("J", c.J);
    v.req("R", c.R);
    v.req("A", c.A);
    v.opt("start", c.start);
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
}

}  // namespace pkc::codec
