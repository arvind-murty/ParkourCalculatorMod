// The field lists of the ladder requests' entry windows and the generation results.
#pragma once

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "pkc/movement/ladder/schedules.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ScheduleRejection> {
    inline static constexpr std::array<std::pair<ScheduleRejection, std::string_view>, 9> values{{
        {ScheduleRejection::airborne_terminal_required, "airborne_terminal_required"},
        {ScheduleRejection::bottom_exit_y, "bottom_exit_y"},
        {ScheduleRejection::early_landing, "early_landing"},
        {ScheduleRejection::inside_y, "inside_y"},
        {ScheduleRejection::ladder_ceiling_successor, "ladder_ceiling_successor"},
        {ScheduleRejection::landing_horizon, "landing_horizon"},
        {ScheduleRejection::side_exit_y, "side_exit_y"},
        {ScheduleRejection::top_exit_y, "top_exit_y"},
        {ScheduleRejection::vertical_model, "vertical_model"}}};
};

template <>
struct EnumNames<GenerationTermination> {
    inline static constexpr std::array<std::pair<GenerationTermination, std::string_view>, 6> values{{
        {GenerationTermination::cancelled, "cancelled"},
        {GenerationTermination::deadline, "deadline"},
        {GenerationTermination::exhausted, "exhausted"},
        {GenerationTermination::mask_work_limit, "mask_work_limit"},
        {GenerationTermination::schedule_limit, "schedule_limit"},
        {GenerationTermination::skeleton_limit, "skeleton_limit"}}};
};

PKC_RECORD(LadderEntry);
PKC_RECORD(EntryWindow);
PKC_RECORD(ScheduleStats);
PKC_RECORD(TimingGroup);
PKC_RECORD(GenerationRun);
PKC_RECORD(LadderSchedules);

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
void describe(R& w, V& v, EntryWindow*) {
    describe(w.entry, v, static_cast<LadderEntry*>(nullptr));
    v.req("entryStates", w.entry_states);
}

template <class R, class V>
void describe(R& s, V& v, ScheduleStats*) {
    v.req("skeletonOrigins", s.skeleton_origins);
    v.req("duplicateSkeletons", s.duplicate_skeletons);
    v.req("skeletons", s.skeletons);
    v.req("maskWork", s.mask_work);
    v.req("verticalTraces", s.vertical_traces);
    v.req("generated", s.generated);
    v.req("rejected", s.rejected);
    v.req("entryDelayClipped", s.entry_delay_clipped);
}

template <class R, class V>
void describe(R& g, V& v, TimingGroup*) {
    v.req("airtime", g.airtime);
    v.req("postExitTicks", g.post_exit_ticks);
    v.req("scheduleIndices", g.schedule_indices);
}

template <class R, class V>
void describe(R& r, V& v, GenerationRun*) {
    v.req("entryWindows", r.entry_windows);
    v.req("stats", r.stats);
    v.req("termination", r.termination);
    v.req("generationComplete", r.generation_complete);
    v.req("heuristicDrops", r.heuristic_drops);
}

template <class R, class V>
void describe(R& r, V& v, LadderSchedules*) {
    v.req("schedules", r.schedules);
    describe(r.run, v, static_cast<GenerationRun*>(nullptr));
    v.req("timingGroups", r.timing_groups);
}

}  // namespace pkc::codec
