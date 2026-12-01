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
    std::string family, channel;
    std::optional<std::int64_t> first_validated_state, first_candidate_state;
    std::vector<std::int64_t> unresolved_states;
    std::optional<OrderedMap<std::int64_t>> first_hit_lower_bounds;
    std::optional<std::vector<ContactEvent>> contact_events;
};

// A checked ladder schedule request with its defaults: the initial Y state, the ladder region's heights
// [min_y, max_y), the entry windows, the landing top (absent when the schedules finish at the exit), the exit kinds
// and states to try, the input horizon and entry delay, whether to jump at the start and allow the primary climb, the
// generation limits and the contact variants.
struct LadderRequest {
    ScalarState initial;
    std::int64_t min_y = 0, max_y = 0;
    std::vector<LadderEntry> entries;
    std::optional<Num> target_top;
    std::vector<std::string> exit_kinds;
    std::vector<std::int64_t> exit_states;
    std::int64_t max_inputs = 40, entry_delay = 5, max_skeletons = 2048, max_mask_work = 200000,
                 max_schedules = 10000;
    bool jump_at_start = false, allow_primary_climb = true, finish_at_exit = false;
    std::vector<std::vector<ContactEvent>> contact_variants;
};

// A generated ladder schedule: its entry (face family and channel, state and delay), whether the primary climb is
// allowed, the first climb hit's lower bound, its exit state and kind, its ticks and contact events, its climb (primary
// hits, window and stops), its sneaks and ladder ticks, its vertical trace, the inputs around the ladder, its movement
// units and whether it ends airborne or landed.
struct LadderSchedule {
    std::string entry_family, entry_channel;
    std::int64_t entry_state = 0, entry_delay = 0;
    bool allow_primary_climb = true;
    std::int64_t first_hit_lower_bound = 0, exit_state = 0;
    std::string exit_kind;
    std::int64_t ticks = 0;
    std::vector<ContactEvent> contact_events;
    std::vector<bool> hit;
    Nullable<ClimbWindow> climb_window;
    std::vector<std::int64_t> stop_inputs;
    bool beginning_stop = false, end_stop = false;
    std::vector<bool> sneak, ladder_ticks;
    Trace trace;
    std::int64_t post_exit_ticks = 0, first_clamped_input = 0, exit_input = 0;
    Nullable<std::int64_t> last_climb_eligible_input;
    std::vector<MovementUnit> movement_units;
    std::string terminal;  // airborne or landed
};

// The checked request with its defaults; an invalid request throws std::invalid_argument.
LadderRequest prepare_ladder_request(const Value& request);

struct ScheduleStops {
    std::function<bool()> deadline_passed;  // empty: no deadline
    std::function<bool()> cancelled;        // empty: never
};

// generate_ladder_schedules(request, cancel_event=..., deadline=...): the schedules, the entry windows, the stats
// and how the run ended, as JSON for the ladder modules that hold it.
Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops = {});

}  // namespace pkc
