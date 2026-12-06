// tests/support/ladder_composition's builders.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/contacts.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/ladder/transfers.hpp"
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

// The ceiling functions (movement/ladder/ceiling.hpp, ceiling_sequence) on fixture JSON, each result as JSON.
std::pair<Array, Array> own_ceiling_contacts(const Array& contacts, const Array& units);
Value own_schedule_ceilings(const Value& schedule, const Value& region_id);
Array predict_ceiling_sequences(const Array& solids, const Value& schedule, const Face& option, std::int64_t start,
                                std::optional<std::int64_t> end);
Array ceiling_sequence(const Array& solids, const Value& schedule, const Face& option, std::int64_t start = 0);

// The ladder schedule, contact and choice functions on fixture JSON, each result as JSON (null for none). Fixture
// events and schedules are completed from the records' defaults.
LadderEvent event_of(const Value& event);
Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops = {});
Value mixed_schedule_pool(const Value& request, const Array& solids, const Array& schedules, std::int64_t max_variants,
                          std::int64_t max_events, const ContactStops& stops);
// Seeds are ladder schedules or {ticks, trace, ladderTicks} traces.
Value contact_variants(const Array& solids, std::int64_t horizon, const Array& seeds, std::int64_t start,
                       std::optional<std::int64_t> end, const Array& existing, std::int64_t max_variants,
                       std::int64_t max_events, const ContactStops& stops);
std::vector<Array> contact_combinations(const Array& pool, std::int64_t max_events, std::int64_t limit,
                                        const Array& ladder_windows, bool independent);
// {profiles, attempts, workLimit}.
Value generate_contact_profiles(const Value& source_top, const Value& target_top, const Array& opportunities,
                                std::int64_t max_inputs, std::int64_t max_events, std::int64_t limit);
Value contact_profile(const Value& source_top, const Value& target_top, const Array& events,
                      const ContactProfileOptions& options);
Array ceiling_opportunities(const Array& solids, std::int64_t horizon);
Array contact_opportunities(const Array& solids, std::int64_t horizon, bool ceilings, bool horizontal);
std::vector<Face> ceiling_options(const Array& solids);
std::vector<Face> solid_contact_options(const Array& solids, int axis, std::int64_t sign, double clearance,
                                        const std::vector<std::int64_t>& members);
ContactSignature contact_signature(const Array& events);
Value ladder_event_choice(const Value& event, std::int64_t start = 0);
Value with_contacts(const Value& schedule, const Array& extra, const Value& column, const Value& wall,
                    const Value& target_top, std::int64_t max_inputs);
Value movement_choice_value(MovementType kind, const Value& initial, const Value& trace, const Array& contacts,
                            const Array& units, const Array& ladder_events);

// The episode composition and ladder transfers on fixture JSON, each result as JSON (null for none).
LadderComposition composition_of(const Value& program);
Value compose_ladder_episodes(const Value& source_top, const Value& target_top, const Value& episodes,
                              const EpisodeOptions& options);
Value open_program(const Value& event);
Value program_seed(const Value& program, std::int64_t horizon);  // {ticks, trace, ladderTicks}
// A null sneak or contacts: the prefix's.
Value recompose(const Value& prefix, const Value& episodes, const Value& target_top, std::int64_t max_inputs,
                const Value& sneak, const Value& contacts);
Value finish_programs(const Value& prefix, const Value& target_top, const Array& solids, std::int64_t max_inputs,
                      std::int64_t max_contact_variants, std::int64_t max_events, const ContactStops& stops);
Value append_ladder_programs(const Value& prefix, const Value& column, const Value& wall, const AppendOptions& options,
                             const ContactStops& stops);
// The target is a support ({top, bounds}); {programs, report}.
Value iter_chain_programs(const Value& first, const Array& regions, const Array& solids, const Value& target,
                          const ChainOptions& options, const ContactStops& stops);

}  // namespace pkc::test
