// The codec descriptions of exclusion proofs, the reserves they keep and their recoveries.
#pragma once

#include "pkc/search/exclusions.hpp"
#include "pkc/search/node.hpp"
#include "../reachability/records.hpp"
#include "../screen_records.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "anchors/guide_records.hpp"
#include "comparison_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<RecoveryReason> {
    inline static constexpr std::array<std::pair<RecoveryReason, std::string_view>, 5> values{{
        {RecoveryReason::descendant_failed, "descendant_failed"},
        {RecoveryReason::frame_best_failed, "frame_best_failed"},
        {RecoveryReason::frame_options_failed, "frame_options_failed"},
        {RecoveryReason::restored_internal_preparation_failed, "restored_internal_preparation_failed"},
        {RecoveryReason::restored_preparation_oracle_rejected, "restored_preparation_oracle_rejected"}}};
};

template <>
struct EnumNames<LedgerSource> {
    inline static constexpr std::array<std::pair<LedgerSource, std::string_view>, 2> values{{
        {LedgerSource::ordinary, "ordinary"},
        {LedgerSource::faster_takeoff, "faster_takeoff"}}};
};

template <>
struct EnumNames<ExclusionScope> {
    inline static constexpr std::array<std::pair<ExclusionScope, std::string_view>, 2> values{{
        {ExclusionScope::owned_proposal, "owned_proposal"},
        {ExclusionScope::unused_extension, "unused_extension"}}};
};

template <>
struct EnumNames<TakeoffOutcome> {
    inline static constexpr std::array<std::pair<TakeoffOutcome, std::string_view>, 4> values{{
        {TakeoffOutcome::kept, "kept"},
        {TakeoffOutcome::dominated, "dominated"},
        {TakeoffOutcome::unreached, "unreached"},
        {TakeoffOutcome::held, "held"}}};
};

PKC_RECORD(ExclusionProof);
PKC_RECORD(Recovery);
PKC_RECORD(FrontierExclusion);
PKC_RECORD(NaturalFit);
PKC_RECORD(HopFit);
PKC_RECORD(TakeoffLog);
PKC_RECORD(LedgerMove);
PKC_RECORD(TimeBoundExclusion);
PKC_RECORD(MinimumRunExclusion);

template <class R, class V>
void describe(R& p, V& v, ExclusionProof*) {
    v.req("reason", p.reason);
    v.opt("elapsedInputs", p.elapsed_inputs);
    v.opt("incumbentTick", p.incumbent_tick);
    v.opt("frameBestTick", p.frame_best_tick);
    v.opt("remainingBound", p.remaining_bound);
    v.opt("span", p.span);
    v.opt("revision", p.revision);
    v.opt("transfer", p.transfer);
    v.opt("heuristic", p.heuristic);
    v.opt("comparison", p.comparison);
}

template <class R, class V>
void describe(R& r, V& v, Recovery*) {
    v.req("reason", r.reason);
    v.opt("candidate", r.candidate);
    v.opt("model", r.model);
    v.opt("frame", r.frame);
    v.opt("frameBestTick", r.frame_best_tick);
}

template <class R, class V>
void describe(R& e, V& v, TimeBoundExclusion*) {
    v.req("id", e.id);
    v.req("proof", e.proof);
}

template <class R, class V>
void describe(R& e, V& v, MinimumRunExclusion*) {
    v.req("frame", e.frame);
    v.req("candidate", e.candidate);
    v.req("proof", e.proof);
    v.req("program", e.program);
    v.req("span", e.span);
    v.req("decision", e.decision);
    v.req("isTurnaround", e.is_turnaround);
    v.req("latchRevision", e.latch_revision);
    v.opt("restored", e.restored);
    v.opt("recovery", e.recovery);
    v.opt("retired", e.retired);
    v.opt("restorationExclusion", e.restoration_exclusion);
}

template <class R, class V>
void describe(R& e, V& v, FrontierExclusion*) {
    v.req("id", e.id);
    v.req("ticks", e.ticks);
    v.opt("scope", e.scope);
    v.req("proof", e.proof);
    v.opt("node", e.node);
}

template <class R, class V>
void describe(R& f, V& v, NaturalFit*) {
    v.req("q", f.q);
    v.req("g", f.g);
    v.req("room", f.room);
    v.req("travel", f.travel);
    v.req("fits", f.fits);
}

template <class R, class V>
void describe(R& h, V& v, HopFit*) {
    describe(h.fit, v, static_cast<NaturalFit*>(nullptr));
    v.req("face", h.face);
    v.req("total", h.total);
}

template <class R, class V>
void describe(R& l, V& v, TakeoffLog*) {
    v.req("node", l.node);
    v.req("key", l.key);
    v.req("k", l.k);
    v.req("total", l.total);
    v.req("A", l.airtime);
    v.req("N", l.landing_limit);
    v.req("lower", l.lower);
    v.req("round", l.round);
    v.req("outcome", l.outcome);
    v.req("nodes", l.nodes);
    v.opt("room", l.room);
    v.opt("travel", l.travel);
}

template <class R, class V>
void describe(R& m, V& v, LedgerMove*) {
    v.req("node", m.node);
    v.req("source", m.source);
    v.req("from", m.from);
    v.req("face", m.face);
    v.req("runTicks", m.run_ticks);
    v.req("ticks", m.ticks);
    v.req("jump", m.jump);
    v.opt("case", m.movement_case);
    v.opt("via", m.via);
}

}  // namespace pkc::codec
