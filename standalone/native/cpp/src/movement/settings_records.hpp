// Codec descriptions of the movement settings.
#pragma once

#include "pkc/movement/settings.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

PKC_RECORD(MovementSettings);

template <class R, class V>
void describe(R& s, V& v, MovementSettings*) {
    v.req("maxEntryInputs", s.max_entry_inputs);
    v.req("types", s.types);
}

}  // namespace pkc::codec
