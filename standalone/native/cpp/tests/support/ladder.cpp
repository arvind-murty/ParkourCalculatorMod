#include "support/ladder.hpp"

#include <cstddef>
#include <cstdint>
#include <tuple>
#include <vector>

#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "movement/contact_records.hpp"
#include "movement/ladder/choices_internal.hpp"
#include "movement/ladder/composition_records.hpp"
#include "movement/ladder/schedule_records.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"
#include "codec.hpp"
#include "program_records.hpp"
#include "numerics/records.hpp"
#include "schema.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"

namespace pkc::test {

Airborne airborne_case() {
    const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest, read after static initialization
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-8, -5, -8, 8, 12, 8],
        "blocks": [{"id": "start", "boxes": [[-1, 0, -1, 1, 1, 0]]}, {"id": "a", "boxes": [[1, 0, 0, 2, 2, 1]]},
                   {"id": "b", "boxes": [[1, 0, 2, 2, 3, 3]]}], "startBlock": "start", "goalBlock": "b",
        "climbableCells": [[0, 0, 0], [0, 1, 0], [0, 0, 2], [0, 1, 2], [0, 2, 2]],
        "maxJumps": 1, "maxRunTicksPerJump": 0, "maxTotalRunTicks": 0, "maxContactCombinations": 0})"));
    request.insert(request.begin() + 3,
                   {"initial", object({{"position", json("[0.6, 1, -0.2]")},
                                       {"velocity", array({real(.1), real(kRestCarry), real(.3)})}})});
    const Value request_value = object(request);
    const Value scene = to_value(prepare_scene(request_value));
    const Value columns = ladder_columns(key(request_value, "climbableCells"));
    const Value& solids = key(key(scene, "collisionScene"), "solids");
    Array walls;
    for (const Value& c : items(columns)) {
        const Value climb = climb_walls(c, solids);
        walls.push_back(first_where(climb, [](const Value& w) {
            return is(key(w, "axis"), "X") && json_equal(key(w, "direction"), integer_value(1));
        }));
    }
    const std::vector<std::tuple<std::size_t, std::int64_t, std::int64_t, std::int64_t, std::int64_t>> parts{
        {0, 1, 6, 0, 5}, {1, 11, 25, 10, 24}};
    Array episodes;
    for (const auto& [i, entry, leave, from, to] : parts) {
        const Value& col = items(columns).at(i);
        const Value& wall = walls.at(i);
        const Value channels = entry_channels(col, wall);
        const Value face = first_where(channels, [](const Value& f) {
            return is(key(f, "family"), "side") && json_equal(key(f, "direction"), integer_value(-1));
        });
        const Value exits = exit_faces(col, json("[0.7, 2.5]"));
        const Value exit_face = first_where(exits, [](const Value& f) {
            return is(key(f, "axis"), "Z") && json_equal(key(f, "direction"), integer_value(1));
        });
        Array hits;
        for (std::int64_t t = from; t < to; ++t) hits.push_back(integer_value(t));
        episodes.push_back(object({{"column", col}, {"wall", wall}, {"entryState", integer_value(entry)},
                                   {"exitState", integer_value(leave)}, {"hitInputs", array(hits)}, {"entryFace", face},
                                   {"exitFace", exit_face}, {"exitKind", text("top")}}));
    }
    EpisodeOptions options;
    options.max_inputs = 60;
    options.initial_velocity = kRestCarry;
    const Value program = test::compose_ladder_episodes(integer_value(1), integer_value(3), array(episodes), options);
    return {scene, array(episodes), program};
}

Value traced(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const Value& jump,
             const Value& target_top, const Value& min_landing_state, const Value& contacts,
             const Value& occupied_y_bounds, bool stop_on_landing, const Value& threshold) {
    const std::vector<bool> hits = flag_list(hit, "hit");
    TraceOptions options;
    if (!is_null(target_top)) options.target_top = num(target_top);
    options.min_landing_state = as_int(min_landing_state);
    if (!is_null(occupied_y_bounds))
        options.occupied_y = std::make_pair(num(items(occupied_y_bounds).at(0)), num(items(occupied_y_bounds).at(1)));
    options.stop_on_landing = stop_on_landing;
    return codec::encode(trace_ladder_schedule(
        initial_y_state(initial), flag_list(ladder, "ladder"), flag_list(sneak, "Sneak"), hits,
        impulse_list(jump, hits.size()),
        is_null(contacts) ? std::vector<VerticalContact>{} : vertical_contacts_from_value(contacts), num(threshold),
        options));
}

namespace {

std::vector<BlockCell> cells_of(const Value& cells) {
    return codec::from_value<std::vector<BlockCell>>(cells, "cells");
}
LadderRegion region_of(const Value& region) { return codec::from_value<LadderRegion>(region, "region"); }
std::vector<Box> solids_of(const Value& solids) { return codec::from_value<std::vector<Box>>(solids, "solids"); }

}  // namespace

Value ladder_columns(const Value& cells) { return codec::encode(pkc::ladder_columns(cells_of(cells))); }
Value ladder_regions(const Value& cells) { return codec::encode(pkc::ladder_regions(cells_of(cells))); }
Value climb_walls(const Value& region, const Value& solids) {
    return codec::encode(pkc::climb_walls(region_of(region), solids_of(solids)));
}
Value movement_contexts(const Value& region, const Value& solids, bool include_fall) {
    return codec::encode(pkc::movement_contexts(region_of(region), solids_of(solids), include_fall));
}
Value entry_channels(const Value& region, const Value& wall) {
    return codec::encode(pkc::entry_channels(region_of(region), codec::from_value<ClimbWall>(wall, "wall")));
}
Value exit_faces(const Value& region, const Value& target) {
    return codec::encode(
        pkc::exit_faces(region_of(region), codec::from_value<std::array<double, 2>>(target, "target")));
}
Value schedule_constraints(const Value& schedule, const Value& region, const Value& wall, const Value& entry_face,
                           const Value& exit_face, const Value& start) {
    const ScheduleConstraints built = pkc::schedule_constraints(
        schedule_of(schedule), region_of(region), codec::from_value<ClimbWall>(wall, "wall"),
        codec::from_value<LadderFace>(entry_face, "entry face"),
        is_null(exit_face) ? std::nullopt : std::optional(codec::from_value<LadderFace>(exit_face, "exit face")),
        as_int(start));
    return array({to_value(built.rows), codec::encode(built.contacts), codec::encode(built.scene_contacts)});
}

std::pair<Array, Array> own_ceiling_contacts(const Array& contacts, const Array& units) {
    const auto [owned_contacts, owned_units] =
        pkc::own_ceiling_contacts(contact_events_from_value(array(contacts)),
                                  codec::from_value<std::vector<MovementUnit>>(array(units), "units"));
    return {items(codec::encode(owned_contacts)), items(codec::encode(owned_units))};
}
Value own_schedule_ceilings(const Value& schedule, const Value& region_id) {
    return codec::encode(pkc::own_schedule_ceilings(
        schedule_of(schedule), is_null(region_id) ? std::nullopt : std::optional(as_text(region_id))));
}
Array predict_ceiling_sequences(const Array& solids, const Value& schedule, const Face& option, std::int64_t start,
                                std::optional<std::int64_t> end) {
    const LadderSchedule s = schedule_of(schedule);
    return items(codec::encode(pkc::predict_ceiling_sequences(solids_of(array(solids)), s.ticks, s.trace, s.ladder_ticks,
                                                              pkc::ladder_units(s, std::nullopt), option, start, end)));
}
Array ceiling_sequence(const Array& solids, const Value& schedule, const Face& option, std::int64_t start) {
    const LadderSchedule s = schedule_of(schedule);
    return items(
        codec::encode(pkc::ceiling_sequence(solids_of(array(solids)), s.ticks, s.trace, s.ladder_ticks, option, start)));
}

namespace {

std::vector<Box> boxes_of(const Array& solids) { return codec::from_value<std::vector<Box>>(array(solids), "solids"); }
std::optional<double> top_of(const Value& top) { return is_null(top) ? std::nullopt : std::optional(num(top)); }
template <class T>
Value value_or_null(const std::optional<T>& found) {
    return found ? codec::encode(*found) : kNull;
}

}  // namespace

LadderEvent event_of(const Value& event) {
    return codec::from_value<LadderEvent>(merged(codec::encode(LadderEvent{}), event), "event");
}
Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops) {
    return codec::encode(pkc::generate_ladder_schedules(prepare_ladder_request(request), stops));
}
Value mixed_schedule_pool(const Value& request, const Array& solids, const Array& schedules, std::int64_t max_variants,
                          std::int64_t max_events, const ContactStops& stops) {
    std::vector<LadderSchedule> typed;
    for (const Value& s : schedules) typed.push_back(schedule_of(s));
    return codec::encode(pkc::mixed_schedule_pool(prepare_ladder_request(request), boxes_of(solids), typed,
                                                  max_variants, max_events, stops));
}
Value contact_variants(const Array& solids, std::int64_t horizon, const Array& seeds, std::int64_t start,
                       std::optional<std::int64_t> end, const Array& existing, std::int64_t max_variants,
                       std::int64_t max_events, const ContactStops& stops) {
    std::vector<ContactSeed> typed;
    for (const Value& seed : seeds)
        typed.push_back(get(fields(seed), "entryState")
                            ? schedule_seed(schedule_of(seed))
                            : ContactSeed{as_int(at(fields(seed), "ticks")),
                                          codec::from_value<Trace>(at(fields(seed), "trace"), "trace"),
                                          codec::from_value<std::vector<bool>>(at(fields(seed), "ladderTicks"),
                                                                               "ladderTicks"),
                                          {}});
    return codec::encode(pkc::contact_variants(boxes_of(solids), horizon, typed, start, end,
                                               contact_events_from_value(array(existing)), max_variants, max_events,
                                               stops));
}
std::vector<Array> contact_combinations(const Array& pool, std::int64_t max_events, std::int64_t limit,
                                        const Array& ladder_windows, bool independent) {
    std::vector<LadderWindow> windows;
    for (const Value& w : ladder_windows)
        windows.push_back({as_int(at(fields(w), "start")), as_int(at(fields(w), "end"))});
    ContactCombinations stream(contact_events_from_value(array(pool)), max_events, limit, windows, {}, independent);
    std::vector<Array> out;
    while (auto chosen = stream.next()) out.push_back(items(codec::encode(*chosen)));
    return out;
}
Value generate_contact_profiles(const Value& source_top, const Value& target_top, const Array& opportunities,
                                std::int64_t max_inputs, std::int64_t max_events, std::int64_t limit) {
    const ContactProfiles generated =
        pkc::generate_contact_profiles(num(source_top), top_of(target_top),
                                       contact_events_from_value(array(opportunities)), max_inputs, max_events, limit,
                                       std::nullopt, std::nullopt, {}, {}, std::nullopt);
    return object({{"profiles", codec::encode(generated.profiles)},
                   {"attempts", integer_value(generated.attempts)},
                   {"workLimit", integer_value(generated.work_limit)}});
}
Value contact_profile(const Value& source_top, const Value& target_top, const Array& events,
                      const ContactProfileOptions& options) {
    return value_or_null(
        pkc::contact_profile(num(source_top), top_of(target_top), contact_events_from_value(array(events)), options));
}
Array ceiling_opportunities(const Array& solids, std::int64_t horizon) {
    return items(codec::encode(pkc::ceiling_opportunities(boxes_of(solids), horizon)));
}
Array contact_opportunities(const Array& solids, std::int64_t horizon, bool ceilings, bool horizontal) {
    return items(
        codec::encode(pkc::contact_opportunities(boxes_of(solids), horizon, std::nullopt, ceilings, horizontal)));
}
std::vector<Face> ceiling_options(const Array& solids) { return pkc::ceiling_options(boxes_of(solids)); }
std::vector<Face> solid_contact_options(const Array& solids, int axis, std::int64_t sign, double clearance,
                                        const std::vector<std::int64_t>& members) {
    return pkc::solid_contact_options(boxes_of(solids), axis, sign, clearance, members);
}
ContactSignature contact_signature(const Array& events) {
    return pkc::contact_signature(contact_events_from_value(array(events)));
}
Value ladder_event_choice(const Value& event, std::int64_t start) {
    return value_or_null(pkc::ladder_event_choice(event_of(event), start));
}
Value with_contacts(const Value& schedule, const Array& extra, const Value& column, const Value& wall,
                    const Value& target_top, std::int64_t max_inputs) {
    return value_or_null(pkc::with_contacts(schedule_of(schedule), contact_events_from_value(array(extra)),
                                            codec::from_value<LadderRegion>(column, "column"),
                                            codec::from_value<ClimbWall>(wall, "wall"), top_of(target_top),
                                            max_inputs));
}
Value movement_choice_value(MovementType kind, const Value& initial, const Value& trace, const Array& contacts,
                            const Array& units, const Array& ladder_events) {
    std::vector<LadderEvent> events;
    for (const Value& e : ladder_events) events.push_back(event_of(e));
    return value_or_null(ladder_choice(kind, initial_y_state(initial), codec::from_value<Trace>(trace, "trace"),
                                       contact_events_from_value(array(contacts)),
                                       codec::from_value<std::vector<MovementUnit>>(array(units), "units"), events));
}

LadderComposition composition_of(const Value& program) {
    return codec::from_value<LadderComposition>(program, "program");
}
Value compose_ladder_episodes(const Value& source_top, const Value& target_top, const Value& episodes,
                              const EpisodeOptions& options) {
    return value_or_null(pkc::compose_ladder_episodes(
        num(source_top), top_of(target_top), codec::from_value<std::vector<LadderEpisode>>(episodes, "episodes"),
        options));
}
Value open_program(const Value& event) { return value_or_null(pkc::open_program(event_of(event))); }
Value program_seed(const Value& program, std::int64_t horizon) {
    const ContactSeed seed = pkc::program_seed(composition_of(program), horizon);
    return object({{"ticks", integer_value(seed.ticks)},
                   {"trace", codec::encode(seed.trace)},
                   {"ladderTicks", codec::encode(seed.ladder_ticks)}});
}
Value recompose(const Value& prefix, const Value& episodes, const Value& target_top, std::int64_t max_inputs,
                const Value& sneak, const Value& contacts) {
    return value_or_null(pkc::recompose(
        composition_of(prefix), codec::from_value<std::vector<LadderEpisode>>(episodes, "episodes"),
        top_of(target_top), max_inputs,
        is_null(sneak) ? std::nullopt : std::optional(codec::from_value<std::vector<bool>>(sneak, "sneak")),
        is_null(contacts) ? std::nullopt : std::optional(contact_events_from_value(contacts))));
}
Value finish_programs(const Value& prefix, const Value& target_top, const Array& solids, std::int64_t max_inputs,
                      std::int64_t max_contact_variants, std::int64_t max_events, const ContactStops& stops) {
    return codec::encode(pkc::finish_programs(composition_of(prefix), num(target_top), boxes_of(solids), max_inputs,
                                              max_contact_variants, max_events, stops));
}
Value append_ladder_programs(const Value& prefix, const Value& column, const Value& wall, const AppendOptions& options,
                             const ContactStops& stops) {
    return codec::encode(pkc::append_ladder_programs(composition_of(prefix),
                                                     codec::from_value<LadderRegion>(column, "column"),
                                                     codec::from_value<ClimbWall>(wall, "wall"), options, stops));
}
Value iter_chain_programs(const Value& first, const Array& regions, const Array& solids, const Value& target,
                          const ChainOptions& options, const ContactStops& stops) {
    return codec::encode(pkc::iter_chain_programs(
        event_of(first), codec::from_value<std::vector<LadderRegion>>(array(regions), "regions"), boxes_of(solids),
        codec::from_value<Support>(merged(codec::encode(Support{}), target), "target"), options, stops));
}

}  // namespace pkc::test
