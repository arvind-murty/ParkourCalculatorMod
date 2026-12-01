// tests/support/ladder_composition's builders.
#pragma once

#include "pkc/value.hpp"

namespace pkc::test {

// An airborne ladder composition case: (scene, episodes, program).
struct Airborne {
    Value scene, episodes, program;
};
Airborne airborne_case();

// trace_ladder_schedule on JSON arguments as the ladder fixtures give them (a null jump, target top, contacts or
// occupied bounds is none), the trace as JSON.
Value traced(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const Value& jump,
             const Value& target_top, const Value& min_landing_state, const Value& contacts,
             const Value& occupied_y_bounds, bool stop_on_landing, const Value& threshold);

}  // namespace pkc::test
