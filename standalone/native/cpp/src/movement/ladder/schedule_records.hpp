// The field list of the ladder requests' entry windows.
#pragma once

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "pkc/movement/ladder/schedules.hpp"

namespace pkc::codec {

PKC_RECORD(LadderEntry);

template <class R, class V>
void describe(R& e, V& v, LadderEntry*) {
    v.req("family", e.family);
    v.req("channel", e.channel);
    v.opt("firstValidatedState", e.first_validated_state);
    v.opt("firstCandidateState", e.first_candidate_state);
    v.req("unresolvedStates", e.unresolved_states);
    v.opt("firstHitLowerBounds", e.first_hit_lower_bounds);
    v.opt("contactEvents", e.contact_events);
}

}  // namespace pkc::codec
