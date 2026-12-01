#include "support/ladder.hpp"

#include <cstddef>
#include <cstdint>
#include <tuple>
#include <vector>

#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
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
    options.initial_velocity = real(kRestCarry);
    const Value program = compose_ladder_episodes(integer_value(1), integer_value(3), array(episodes), options);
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
    return codec::encode(pkc::exit_faces(region_of(region), codec::from_value<std::array<Num, 2>>(target, "target")));
}
Value schedule_constraints(const Value& schedule, const Value& region, const Value& wall, const Value& entry_face,
                           const Value& exit_face, const Value& start) {
    const ScheduleConstraints built = pkc::schedule_constraints(
        schedule, region_of(region), codec::from_value<ClimbWall>(wall, "wall"),
        codec::from_value<LadderFace>(entry_face, "entry face"),
        is_null(exit_face) ? std::nullopt : std::optional(codec::from_value<LadderFace>(exit_face, "exit face")),
        as_int(start));
    return array({to_value(built.rows), codec::encode(built.contacts), array(built.scene_contacts)});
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
Array predict_ceiling_sequences(const Value& schedule, const FaceOption& option, std::int64_t start,
                                std::optional<std::int64_t> end) {
    const LadderSchedule s = schedule_of(schedule);
    return items(codec::encode(pkc::predict_ceiling_sequences(s.ticks, s.trace, s.ladder_ticks,
                                                              pkc::ladder_units(s, std::nullopt), option, start, end)));
}
Array ceiling_sequence(const Value& schedule, const FaceOption& option, std::int64_t start) {
    const LadderSchedule s = schedule_of(schedule);
    return items(codec::encode(pkc::ceiling_sequence(s.ticks, s.trace, s.ladder_ticks, option, start)));
}

}  // namespace pkc::test
