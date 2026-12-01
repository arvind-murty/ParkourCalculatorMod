// The codec descriptions of comparison labels and decisions.
#pragma once

#include "pkc/search/comparison.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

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
