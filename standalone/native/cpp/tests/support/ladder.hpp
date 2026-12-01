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

// The ladder geometry (scene/ladders.hpp) on fixture JSON, each result as JSON; schedule_constraints gives
// [rows, contacts, sceneContacts].
Value ladder_columns(const Value& cells);
Value ladder_regions(const Value& cells);
Value climb_walls(const Value& region, const Value& solids);
Value movement_contexts(const Value& region, const Value& solids, bool include_fall);
Value entry_channels(const Value& region, const Value& wall);
Value exit_faces(const Value& region, const Value& target);
Value schedule_constraints(const Value& schedule, const Value& region, const Value& wall, const Value& entry_face,
                           const Value& exit_face, const Value& start);

}  // namespace pkc::test
