// Codec descriptions of the reachability gate's records.
#pragma once

#include "pkc/reachability/service.hpp"
#include "pkc/reachability/viability.hpp"
#include "../codec.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../screen_records.hpp"

namespace pkc::codec {

PKC_RECORD(GateMetrics);
PKC_RECORD(GuideProof);
PKC_RECORD(GateExclusion);
PKC_RECORD(FloorExclusion);
PKC_RECORD(Viability);

template <class R, class V>
void describe(R& m, V& v, GateMetrics*) {
    v.opt("blockTableSeconds", m.block_table_seconds);
    v.extra(m.counts);
}

template <class R, class V>
void describe(R& p, V& v, GuideProof*) {
    v.req("reason", p.reason);
    v.req("side", p.side);
    v.opt("need", p.need);
    v.opt("margin", p.margin);
}

template <class R, class V>
void describe(R& e, V& v, GateExclusion*) {
    v.opt("owner", e.owner);
    v.opt("role", e.role);
    v.opt("reason", e.reason);
    v.req("frame", e.frame);
    v.opt("horizontal", e.horizontal);
    v.req("input", e.input);
    v.req("proof", e.proof);
    v.opt("cases", e.cases);
}

template <class R, class V>
void describe(R& f, V& v, FloorExclusion*) {
    v.req("block", f.block);
    v.req("top", f.top);
    v.req("checkedInputs", f.checked_inputs);
    v.req("maxFeetY", f.max_feet_y);
    v.req("firstExclusion", f.first_exclusion);
}

template <class R, class V>
void describe(R& d, V& v, Viability*) {
    v.req("dead", d.dead);
    v.req("reason", d.reason);
    v.opt("remaining", d.remaining);
    v.opt("block", d.block);
    v.opt("input", d.input);
    v.opt("through", d.through);
    v.opt("enabledTypes", d.enabled_types);
    v.opt("floorExclusions", d.floor_exclusions);
    v.opt("justification", d.justification);
}

}  // namespace pkc::codec
