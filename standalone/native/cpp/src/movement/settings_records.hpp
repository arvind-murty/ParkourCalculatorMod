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
    v.req("maxEntryInputs", d.max_entry_inputs);
    v.req("types", d.types);
}

template <class R, class V>
void describe(R& s, V& v, MovementSettings*) {
    v.req("maxInputs", s.domain.max_inputs);
    v.req("maxEntryInputs", s.domain.max_entry_inputs);
    v.req("types", s.domain.types);
}

}  // namespace pkc::codec
