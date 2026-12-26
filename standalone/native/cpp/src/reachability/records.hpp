// Codec descriptions of the reachability gate's records.
#pragma once

#include "pkc/reachability/service.hpp"
#include "../codec.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "../screen_records.hpp"

namespace pkc::codec {

PKC_RECORD(GateMetrics);
PKC_RECORD(GateExclusion);

template <class R, class V>
void describe(R& m, V& v, GateMetrics*) {
    v.extra(m.counts);
}

template <class R, class V>
void describe(R& e, V& v, GateExclusion*) {
    v.req("owner", e.owner);
    v.req("role", e.role);
    v.req("frame", e.frame);
    v.req("horizontal", e.horizontal);
    v.req("input", e.input);
    v.req("proof", e.proof);
}

}  // namespace pkc::codec
