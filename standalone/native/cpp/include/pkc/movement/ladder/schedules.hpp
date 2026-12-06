// Ladder requests and schedule generation (the climb variants are in movement/unit_generation.hpp). The schedule
// streams are lazy, so the stats count only the skeletons and mask work consumed before a limit stops the run.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/unit_generation.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A ladder request's entry window: the entry face's family (front or side) and channel, its first entry state
// (validated, or a candidate not yet probed), the earlier states left unresolved, lower bounds on the first climb hit
// by entry state, and the window's own contact events.
struct LadderEntry {
    LadderEntryFamily family = LadderEntryFamily::front;
    std::string channel;
    std::optional<std::int64_t> first_validated_state, first_candidate_state;
    std::vector<std::int64_t> unresolved_states;
    std::optional<OrderedMap<std::int64_t>> first_hit_lower_bounds;
    std::optional<std::vector<ContactEvent>> contact_events;
};

// A ladder schedule request with its defaults: the initial Y state, the ladder region's heights [min_y, max_y), the
// entry windows, the landing top (absent when the schedules finish at the exit), the exit kinds and states to try
// (every state when absent), the input horizon and entry delay, whether to jump at the start and allow the primary
// climb, the generation limits and the contact variants.
struct LadderRequest {
    ScalarState initial;
    std::int64_t min_y = 0, max_y = 0;
    std::vector<LadderEntry> entries;
    std::optional<double> target_top;
    std::vector<LadderExitKind> exit_kinds{LadderExitKind::side, LadderExitKind::top, LadderExitKind::bottom};
    std::optional<std::vector<std::int64_t>> exit_states;
    std::int64_t max_inputs = 40, entry_delay = 5, max_skeletons = 2048, max_mask_work = 200000,
                 max_schedules = 10000;
    bool jump_at_start = false, allow_primary_climb = true, finish_at_exit = false;
    std::vector<std::vector<ContactEvent>> contact_variants{{}};
};

// The request checked, its contact events as a shared-movement route of one max_inputs-tick leg validates them; an
// invalid request throws std::invalid_argument.
LadderRequest checked_ladder_request(LadderRequest request);
// The checked request a JSON ladder schedule request gives, with its defaults.
LadderRequest prepare_ladder_request(const Value& request);
// The events as a shared-movement route of one n-tick leg validates them; invalid events throw std::invalid_argument.
std::vector<ContactEvent> checked_events(const std::vector<ContactEvent>& events, std::int64_t n);

struct ScheduleStops {
    std::function<bool()> deadline_passed;  // empty: no deadline
    std::function<bool()> cancelled;        // empty: never
};

// An entry window with the entry states its delay allows inside the input horizon.
struct EntryWindow {
    LadderEntry entry;
    std::vector<std::int64_t> entry_states;
};

// Why a skeleton's vertical trace was rejected; an exit at the wrong height is named by its exit kind.
enum class ScheduleRejection {
    airborne_terminal_required,
    bottom_exit_y,
    early_landing,
    inside_y,
    ladder_ceiling_successor,
    landing_horizon,
    side_exit_y,
    top_exit_y,
    vertical_model
};

// What a generation run saw: the skeletons proposed, deduplicated and kept, the mask work and vertical traces, the
// schedules generated, the rejections by reason name (in first-seen order) and the entry states the horizon clipped.
struct ScheduleStats {
    std::int64_t skeleton_origins = 0, duplicate_skeletons = 0, skeletons = 0, mask_work = 0, vertical_traces = 0,
                 generated = 0;
    OrderedMap<std::int64_t> rejected;
    std::int64_t entry_delay_clipped = 0;
};

// The schedules of one airtime and post-exit length, by index.
struct TimingGroup {
    std::int64_t airtime = 0, post_exit_ticks = 0;
    std::vector<std::int64_t> schedule_indices;
};

enum class GenerationTermination { cancelled, deadline, exhausted, mask_work_limit, schedule_limit, skeleton_limit };

// How a generation run went: its entry windows, stats, how it ended (exhausted, a limit, the deadline or cancelled)
// and whether it was complete or a limit dropped work.
struct GenerationRun {
    std::vector<EntryWindow> entry_windows;
    ScheduleStats stats;
    GenerationTermination termination = GenerationTermination::exhausted;
    bool generation_complete = false, heuristic_drops = false;
};

// A generation run's schedules (vertical checks only; no horizontal solve or ranking ran), the run, and the schedules
// grouped by timing.
struct LadderSchedules {
    std::vector<LadderSchedule> schedules;
    GenerationRun run;
    std::vector<TimingGroup> timing_groups;
};

LadderSchedules generate_ladder_schedules(const LadderRequest& request, const ScheduleStops& stops = {});

}  // namespace pkc
