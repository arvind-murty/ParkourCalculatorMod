// movement/ladder/schedules.py on JSON values: prepare_ladder_request and generate_ladder_schedules (climb_variants is
// in movement/unit_generation.hpp). The schedule streams stay lazy as in the Python, so the stats count only the
// skeletons and mask work consumed before a limit stops the run.
#pragma once

#include <functional>

#include "pkc/value.hpp"

namespace pkc {

// prepare_ladder_request(request): the checked request with its defaults; std::invalid_argument with the Python's
// messages.
Value prepare_ladder_request(const Value& request);

struct ScheduleStops {
    std::function<bool()> deadline_passed;  // time.monotonic() >= deadline; empty: no deadline
    std::function<bool()> cancelled;        // cancel_event.is_set(); empty: never
    // Tests only, unset in production: trace each sneak mask without the occupied-height bounds, the full validation.
    bool complete_traces = false;
};

// generate_ladder_schedules(request, cancel_event=..., deadline=...).
Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops = {});

}  // namespace pkc
