// Ladder requests and schedule generation on JSON values (the climb variants are in movement/unit_generation.hpp). The
// schedule streams are lazy, so the stats count only the skeletons and mask work consumed before a limit stops the
// run.
#pragma once

#include <functional>

#include "pkc/value.hpp"

namespace pkc {

// The checked request with its defaults; an invalid request throws std::invalid_argument.
Value prepare_ladder_request(const Value& request);

struct ScheduleStops {
    std::function<bool()> deadline_passed;  // empty: no deadline
    std::function<bool()> cancelled;        // empty: never
};

// generate_ladder_schedules(request, cancel_event=..., deadline=...).
Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops = {});

}  // namespace pkc
