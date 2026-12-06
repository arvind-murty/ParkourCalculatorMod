// Names and shared semantic fields of search transitions and their opt-in fate records.
#pragma once

#include "pkc/search/events.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "exclusion_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<GoalKind> {
    inline static constexpr std::array<std::pair<GoalKind, std::string_view>, 1> values{{
        {GoalKind::landing, "landing"}}};
};

PKC_RECORD(FaceGoal);

template <class R, class V>
void describe(R& g, V& v, FaceGoal*) {
    v.req("kind", g.kind);
    v.req("face", g.face);
}

template <>
struct EnumNames<SearchEventKind> {
    inline static constexpr std::array<std::pair<SearchEventKind, std::string_view>, 37> values{{
        {SearchEventKind::accepted, "accepted"}, {SearchEventKind::arrival_seen, "arrival_seen"},
        {SearchEventKind::backtrack, "backtrack"}, {SearchEventKind::candidate_exclusion, "candidate_exclusion"},
        {SearchEventKind::choose, "choose"}, {SearchEventKind::descendant_failed, "descendant_failed"},
        {SearchEventKind::dispatch, "dispatch"}, {SearchEventKind::duplicate, "duplicate"},
        {SearchEventKind::emitted, "emitted"}, {SearchEventKind::expanded, "expanded"},
        {SearchEventKind::frame_end_confirmed, "frame_end_confirmed"},
        {SearchEventKind::frame_end_rejected, "frame_end_rejected"}, {SearchEventKind::frame_root, "frame_root"},
        {SearchEventKind::generated_batch, "generated_batch"},
        {SearchEventKind::hard_jump_latched, "hard_jump_latched"},
        {SearchEventKind::held_same_face, "held_same_face"}, {SearchEventKind::held_side, "held_side"},
        {SearchEventKind::incumbent, "incumbent"}, {SearchEventKind::invalid, "invalid"},
        {SearchEventKind::limit_drop, "limit_drop"}, {SearchEventKind::node_solved, "node_solved"},
        {SearchEventKind::open, "open"}, {SearchEventKind::policy_rejected, "policy_rejected"},
        {SearchEventKind::policy_rejected_at_take, "policy_rejected_at_take"},
        {SearchEventKind::preparation_deferral, "preparation_deferral"}, {SearchEventKind::queued, "queued"},
        {SearchEventKind::released, "released"}, {SearchEventKind::reserve_retired, "reserve_retired"},
        {SearchEventKind::restore_alternative, "restore_alternative"},
        {SearchEventKind::restore_node_alternative, "restore_node_alternative"},
        {SearchEventKind::restore_reserve, "restore_reserve"}, {SearchEventKind::restore_run, "restore_run"}, {SearchEventKind::run_base, "run_base"},
        {SearchEventKind::runs_reserved, "runs_reserved"}, {SearchEventKind::scored, "scored"},
        {SearchEventKind::screened, "screened"}, {SearchEventKind::side_settled, "side_settled"}}};
};

template <>
struct EnumNames<MinimumRunRole> {
    inline static constexpr std::array<std::pair<MinimumRunRole, std::string_view>, 3> values{{
        {MinimumRunRole::base, "base"}, {MinimumRunRole::move, "move"}, {MinimumRunRole::scan, "scan"}}};
};
template <>
struct EnumNames<RecordLimit> {
    inline static constexpr std::array<std::pair<RecordLimit, std::string_view>, 2> values{{
        {RecordLimit::inputs, "inputs"}, {RecordLimit::interactions, "interactions"}}};
};
template <>
struct EnumNames<SideSettlement> {
    inline static constexpr std::array<std::pair<SideSettlement, std::string_view>, 2> values{{
        {SideSettlement::held, "held"}, {SideSettlement::queued, "queued"}}};
};

PKC_RECORD(FrameParent);
template <class R, class V>
void describe(R& p, V& v, FrameParent*) {
    v.req("frame", p.frame);
    v.req("candidate", p.candidate);
}

template <class R, class V>
void describe_transition_details(R& t, V& v) {
    v.opt("status", t.status);
    v.opt("termination", t.termination);
    v.opt("span", t.span);
    v.opt("arrival", t.arrival);
    v.opt("objective", t.objective);
    v.opt("count", t.count);
    v.opt("inputs", t.inputs);
    v.opt("revision", t.revision);
    v.opt("exhausted", t.exhausted);
    v.opt("refinement", t.refinement);
    v.opt("cachedWitness", t.cached_witness);
    v.opt("goal", t.goal);
    v.opt("key", t.key);
    v.opt("parent", t.parent);
    v.opt("recovery", t.recovery);
}

}  // namespace pkc::codec
