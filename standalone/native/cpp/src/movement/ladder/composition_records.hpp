// The field lists of ladder episodes, composed ladder programs and the ladder transfer results.
#pragma once

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../contact_records.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/transfers.hpp"
#include "schedule_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ChainTermination> {
    inline static constexpr std::array<std::pair<ChainTermination, std::string_view>, 5> values{{
        {ChainTermination::cancelled, "cancelled"},
        {ChainTermination::deadline, "deadline"},
        {ChainTermination::exhausted, "exhausted"},
        {ChainTermination::invalid_initial_prefix, "invalid_initial_prefix"},
        {ChainTermination::prefix_limit, "prefix_limit"}}};
};

PKC_RECORD(LadderEpisode);
PKC_RECORD(LadderComposition);
PKC_RECORD(LadderExtensions);
PKC_RECORD(FinishedPrograms);
PKC_RECORD(ChainReport);
PKC_RECORD(ChainPrograms);

template <class R, class V>
void describe(R& e, V& v, LadderEpisode*) {
    v.req("column", e.column);
    v.req("wall", e.wall);
    v.req("entryState", e.entry_state);
    v.req("exitState", e.exit_state);
    v.req("hitInputs", e.hit_inputs);
    v.req("entryFace", e.entry_face);
    v.req("exitFace", e.exit_face);
    v.opt("exitKind", e.exit_kind);
    v.opt("climbWindow", e.climb_window);
    v.opt("generatedUnits", e.generated_units);
}

template <class R, class V>
void describe(R& c, V& v, LadderComposition*) {
    v.req("profile", c.profile);
    v.req("ladderEvents", c.ladder_events);
    v.req("trace", c.trace);
    v.req("movementUnits", c.movement_units);
    v.req("terminal", c.terminal);
    v.req("episodes", c.episodes);
}

template <class R, class V>
void describe(R& x, V& v, LadderExtensions*) {
    v.req("programs", x.programs);
    v.req("generated", x.generated);
    v.opt("generation", x.generation);
    v.opt("mixedContacts", x.mixed_contacts);
    v.req("entryWindows", x.entry_windows);
    v.req("unprobedEntries", x.unprobed_entries);
    v.req("entryWindowDrops", x.entry_window_drops);
    v.req("entryHorizon", x.entry_horizon);
    v.req("entryHorizonClipped", x.entry_horizon_clipped);
    v.req("maxPrograms", x.max_programs);
}

template <class R, class V>
void describe(R& f, V& v, FinishedPrograms*) {
    v.req("programs", f.programs);
    v.opt("finalAir", f.final_air);
}

template <class R, class V>
void describe(R& r, V& v, ChainReport*) {
    v.req("generated", r.generated);
    v.req("expandedPrefixes", r.expanded_prefixes);
    v.req("remainingPrefixes", r.remaining_prefixes);
    v.req("termination", r.termination);
    v.req("generation", r.generation);
    v.req("maxInteractions", r.max_interactions);
    v.req("queueDrops", r.queue_drops);
    v.req("maxPending", r.max_pending);
}

template <class R, class V>
void describe(R& c, V& v, ChainPrograms*) {
    v.req("programs", c.programs);
    v.req("report", c.report);
}

}  // namespace pkc::codec
