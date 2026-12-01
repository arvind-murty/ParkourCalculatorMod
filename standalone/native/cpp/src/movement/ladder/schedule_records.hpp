// The field lists of the ladder requests' entry windows and the generated schedules.
#pragma once

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "pkc/movement/ladder/schedules.hpp"

namespace pkc::codec {

PKC_RECORD(LadderEntry);
PKC_RECORD(LadderSchedule);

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

template <class R, class V>
void describe(R& s, V& v, LadderSchedule*) {
    v.req("entryFamily", s.entry_family);
    v.req("entryChannel", s.entry_channel);
    v.req("entryState", s.entry_state);
    v.req("entryDelay", s.entry_delay);
    v.req("allowPrimaryClimb", s.allow_primary_climb);
    v.req("firstHitLowerBound", s.first_hit_lower_bound);
    v.req("exitState", s.exit_state);
    v.req("exitKind", s.exit_kind);
    v.req("ticks", s.ticks);
    v.req("contactEvents", s.contact_events);
    v.req("hit", s.hit);
    v.req("climbWindow", s.climb_window);
    v.req("stopInputs", s.stop_inputs);
    v.req("beginningStop", s.beginning_stop);
    v.req("endStop", s.end_stop);
    v.req("sneak", s.sneak);
    v.req("ladderTicks", s.ladder_ticks);
    v.req("trace", s.trace);
    v.req("postExitTicks", s.post_exit_ticks);
    v.req("firstClampedInput", s.first_clamped_input);
    v.req("exitInput", s.exit_input);
    v.req("lastClimbEligibleInput", s.last_climb_eligible_input);
    v.req("movementUnits", s.movement_units);
    v.req("terminal", s.terminal);
}

}  // namespace pkc::codec
