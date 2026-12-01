// Codec descriptions of the reachability gate's records.
#pragma once

#include "pkc/reachability/service.hpp"
#include "../codec.hpp"

namespace pkc::codec {

PKC_RECORD(GateMetrics);

template <class R, class V>
void describe(R& m, V& v, GateMetrics*) {
    v.opt("blockTableSeconds", m.block_table_seconds);
    v.extra(m.counts);
}

}  // namespace pkc::codec
