// Codec descriptions of the movement settings.
#pragma once

#include "pkc/movement/settings.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

PKC_RECORD(MovementDomain);
PKC_RECORD(MovementSettings);

template <class R, class V>
void describe(R& d, V& v, MovementDomain*) {
    v.req("maxInputs", d.max_inputs);
    v.req("maxInteractions", d.max_interactions);
    v.req("maxEntryInputs", d.max_entry_inputs);
    v.req("types", d.types);
}

template <class R, class V>
void describe(R& s, V& v, MovementSettings*) {
    v.req("maxInputs", s.domain.max_inputs);
    v.req("maxPrefixes", s.max_prefixes);
    v.req("maxQueuedPrefixes", s.max_queued_prefixes);
    v.req("maxChoicesPerType", s.max_choices_per_type);
    v.req("maxInteractions", s.domain.max_interactions);
    v.req("maxEntryInputs", s.domain.max_entry_inputs);
    v.req("expansionsPerProposal", s.expansions_per_proposal);
    v.req("types", s.domain.types);
}

}  // namespace pkc::codec
