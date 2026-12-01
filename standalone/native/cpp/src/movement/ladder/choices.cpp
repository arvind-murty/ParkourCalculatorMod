#include "pkc/movement/ladder/choices.hpp"
#include "choices_internal.hpp"

#include <algorithm>
#include <set>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kBodyHeight = f32(1.8);  // the player's height

bool is_text(const Value& value, const char* expected) {
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
}

int axis_index(const std::string& axis) { return axis == "X" ? 0 : axis == "Y" ? 1 : 2; }

Array slice(const Array& values, std::int64_t start, std::int64_t stop) {  // values[start:stop]
    const std::int64_t size = static_cast<std::int64_t>(values.size());
    start = std::clamp<std::int64_t>(start, 0, size);
    stop = std::clamp<std::int64_t>(stop, start, size);
    return Array(values.begin() + start, values.begin() + stop);
}

Array without_state(const Array& events) {
    Array out;
    for (const Value& e : events) {
        Object event;
        for (const auto& [key, value] : fields(e))
            if (key != "state") event.emplace_back(key, value);
        out.push_back(object(std::move(event)));
    }
    return out;
}

// The text of a tuple key, numbers by value (1 == 1.0).
void key_text(std::string& out, const Value& value) {
    if (const auto* integer = std::get_if<std::int64_t>(&value.data)) {
        out += float_text(static_cast<double>(*integer));
    } else if (const auto* real_value = std::get_if<double>(&value.data)) {
        out += float_text(*real_value);
    } else if (is_list(value)) {
        out += '[';
        for (const Value& v : items(value)) {
            key_text(out, v);
            out += ',';
        }
        out += ']';
    } else {
        out += dumps(value, true, true);
    }
}

std::string event_slot(const Object& event) {  // (offset, axis, plane, direction)
    std::string out;
    key_text(out, array({at(event, "offset"), at(event, "axis"), at(event, "plane"), at(event, "direction")}));
    return out;
}

Value scalar_initial(const Value& initial_value) {
    const Object& initial = fields(initial_value);
    const Value& position = at(initial, "position");
    const Value* ground = get(initial, "onGround");
    const Value* hit = get(initial, "previousHorizontalCollision");
    if (is_list(position))
        return object({{"position", items(position)[1]},
                       {"velocity", items(at(initial, "velocity"))[1]},
                       {"onGround", ground ? *ground : boolean(true)},
                       {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
    return object({{"position", position},
                   {"velocity", at(initial, "velocity")},
                   {"onGround", ground ? *ground : boolean(false)},
                   {"previousHorizontalCollision", hit ? *hit : boolean(false)}});
}

// boundary_state (program.hpp) of a JSON program, as JSON.
Value boundary_value(const Value& program, bool on_ladder) {
    const ScalarState state = boundary_state(program_from_value(program), on_ladder);
    return object({{"position", value(state.position)},
                   {"velocity", value(state.velocity)},
                   {"onGround", boolean(state.on_ground)},
                   {"previousHorizontalCollision", boolean(state.previous_horizontal_collision)}});
}

Object profile_from_trace(const Object& trace, const Array& contacts, const std::optional<Array>& units) {
    const Object& vertical = fields(at(trace, "vertical"));
    Array jump;
    for (const Value& v : items(at(vertical, "jumpVelocity"))) jump.push_back(boolean(!is_null(v)));
    Object profile{{"duration", at(trace, "ticks")},
                   {"position", at(trace, "position")},
                   {"velocity", at(trace, "velocity")},
                   {"grounded", at(trace, "onGround")},
                   {"jump", array(jump)},
                   {"sneak", at(trace, "sneak")},
                   {"ladderTicks", at(trace, "ladderTicks")},
                   {"contacts", at(vertical, "contacts")},
                   {"contactEvents", array(contacts)},
                   {"caseEvents", array({})},
                   {"positionConstraints", array({})},
                   {"landingPhase", text("post")},
                   {"composition", text("movement_program")}};
    put(profile, "generatedUnits", units ? array(*units) : codec::encode(profile_program(profile_timeline(profile))));
    if (num(at(vertical, "threshold")).value != .005) put(profile, "threshold", at(vertical, "threshold"));
    return profile;
}

}  // namespace

Value movement_choice_value(const std::string& kind, const Value& initial, const Object& trace, const Array& contacts,
                            const Array& units, const Array& ladder_events) {
    if (as_text(at(trace, "status")) == "invalid") return kNull;
    Object profile = profile_from_trace(trace, contacts, units);
    put(profile, "constraintOwners", array({}));
    const Array& generated = items(at(profile, "generatedUnits"));
    const auto unit = std::find_if(generated.begin(), generated.end(),
                                   [&](const Value& u) { return is_text(at(fields(u), "type"), kind.c_str()); });
    if (unit == generated.end()) fail("A movement choice must contain its owning type");
    const Value chosen = *unit;
    const Value all = at(profile, "generatedUnits");
    return object({{"unit", chosen},
                   {"units", all},
                   {"initial", scalar_initial(initial)},
                   {"profile", object(std::move(profile))},
                   {"ladderEvents", array(ladder_events)},
                   {"terminalSupport", kNull},
                   {"interaction", boolean(kind != "normal")}});
}

namespace {

std::int64_t truthy_count(const Array& values) {
    return std::count_if(values.begin(), values.end(), [](const Value& v) { return is_truthy(v); });
}

}  // namespace

Array climb_contacts(const Object& schedule, const Object& wall) {
    Array contacts;
    const Array& hit = items(at(schedule, "hit"));
    const Array& position = items(at(fields(at(schedule, "trace")), "position"));
    const std::string& axis = as_text(at(wall, "axis"));
    for (std::size_t t = 0; t < hit.size(); ++t) {
        if (!is_truthy(hit[t])) continue;
        const double y = num(position.at(t + 1)).value;
        const Value* part = nullptr;
        for (const Value& p : items(at(wall, "parts"))) {
            const Array& box = items(at(fields(p), "box"));
            if (y < num(box[4]).value && y + kBodyHeight > num(box[1]).value) {
                part = &p;
                break;
            }
        }
        if (!part) fail("Climb hit has no finite face");
        const Value& box = at(fields(*part), "box");
        contacts.push_back(object({{"leg", integer_value(0)},
                                   {"offset", integer_value(static_cast<std::int64_t>(t))},
                                   {"axis", at(wall, "axis")},
                                   {"plane", at(wall, "plane")},
                                   {"direction", at(wall, "direction")},
                                   {"boxes", array({box})},
                                   {"surface", kNull},
                                   {"regions", array({codec::encode(expanded_face(codec::from_value<Box>(box, "box"),
                                                                                   axis_index(axis),
                                                                                   flt(kSolverMargin)))})},
                                   {"role", text("climb")}}));
    }
    return contacts;
}

Value with_contacts(const Value& schedule_value, const Array& extra, const Object& column, const Object& wall,
                    const Value& target_top, std::int64_t max_inputs) {
    Object s = fields(schedule_value);
    if (is_null(target_top)) max_inputs = as_int(at(s, "exitState"));
    Array selected;
    try {
        Array base = climb_contacts(s, wall);
        if (const Value* events = get(s, "contactEvents"))
            for (const Value& e : items(*events)) base.push_back(e);
        std::set<std::string> original;
        for (const Value& e : base) original.insert(event_slot(fields(e)));
        if (std::all_of(extra.begin(), extra.end(), [&](const Value& e) { return original.count(event_slot(fields(e))) > 0; }))
            return kNull;
        Array stated;
        for (const Value& e : base) stated.push_back(object(with(fields(e), "state", integer_value(as_int(at(fields(e), "offset")) + 1))));
        for (const Value& e : extra) stated.push_back(object(with(fields(e), "state", integer_value(as_int(at(fields(e), "offset")) + 1))));
        selected = merge_contacts(stated, false);
    } catch (const std::invalid_argument&) {
        return kNull;
    }
    const Object& trace = fields(at(s, "trace"));
    ContactProfileOptions options;
    options.max_inputs = max_inputs;
    options.ladder = items(at(s, "ladderTicks"));
    options.sneak = items(at(s, "sneak"));
    options.initial_velocity = items(at(trace, "velocity"))[0];
    options.initial_ground = is_truthy(items(at(trace, "onGround"))[0]);
    options.jump_at_start = !is_null(items(at(fields(at(trace, "vertical")), "jumpVelocity"))[0]);
    options.min_landing_state = as_int(at(s, "exitState"));
    const Value profile_value = contact_profile(items(at(trace, "position"))[0], target_top, selected, options);
    if (is_null(profile_value)) return kNull;
    const Object& profile = fields(profile_value);
    const std::int64_t n = as_int(at(profile, "duration"));
    const Array& ys = items(at(profile, "position"));
    const Array& ladder = items(at(profile, "ladderTicks"));
    const double min_y = num(at(column, "minY")).value, max_y = num(at(column, "maxY")).value;
    for (std::size_t t = 0; t < std::min(ys.size(), ladder.size()); ++t) {
        const double y = num(ys[t]).value;
        if (is_truthy(ladder[t]) && !(min_y <= y && y < max_y)) return kNull;
    }
    const std::int64_t exit_state = as_int(at(s, "exitState"));
    if (exit_state > n ||
        !exit_matches(as_text(at(s, "exitKind")), num(ys.at(static_cast<std::size_t>(exit_state))).value,
                      num(at(column, "minY")).value, num(at(column, "maxY")).value))
        return kNull;
    Array actual;
    for (std::int64_t t = 0; t < n; ++t)
        actual.push_back(boolean(std::any_of(selected.begin(), selected.end(), [&](const Value& e) {
            return as_text(at(fields(e), "axis")) != "Y" && as_int(at(fields(e), "offset")) == t;
        })));
    Array jump;
    for (const Value& j : items(at(profile, "jump"))) jump.push_back(is_truthy(j) ? real(f32(.42)) : kNull);
    TraceOptions landing;
    landing.stop_on_landing = true;
    const Value traced = codec::encode(trace_ladder_schedule(
        initial_y_state(object({{"position", ys[0]},
                               {"velocity", items(at(profile, "velocity"))[0]},
                               {"onGround", items(at(profile, "grounded"))[0]}})),
        flag_list(at(profile, "ladderTicks"), "ladder"), flag_list(at(profile, "sneak"), "Sneak"),
        flag_list(array(actual), "hit"), impulse_list(array(jump), jump.size()),
        vertical_contacts_from_value(at(profile, "contacts")), flt(.005), landing));
    if (as_text(at(fields(traced), "status")) != (is_null(target_top) ? "simulated" : "landed")) return kNull;
    Array hit = items(at(s, "hit"));
    hit.resize(hit.size() + static_cast<std::size_t>(n), boolean(false));
    hit.resize(static_cast<std::size_t>(n));
    Array kept;
    for (const Value& e : selected)
        if (!is_text(at(fields(e), "role"), "climb")) kept.push_back(e);
    put(s, "ticks", integer_value(n));
    put(s, "hit", array(hit));
    put(s, "sneak", at(profile, "sneak"));
    put(s, "ladderTicks", at(profile, "ladderTicks"));
    put(s, "trace", traced);
    put(s, "postExitTicks", integer_value(n - exit_state));
    put(s, "terminal", text(is_null(target_top) ? "airborne" : "landed"));
    put(s, "contactEvents", array(without_state(kept)));
    try {
        const std::string region = as_text(at(column, "id"));
        LadderSchedule schedule = codec::from_value<LadderSchedule>(object(std::move(s)), "schedule");
        schedule.movement_units = ladder_units(schedule, region);
        return codec::encode(own_schedule_ceilings(std::move(schedule), region));
    } catch (const std::invalid_argument&) {
        return kNull;
    }
}

Value ladder_event_choice(const Value& event_value, std::int64_t start) {
    const Object& event = fields(event_value);
    const Object& schedule = fields(at(event, "schedule"));
    const std::int64_t stop = as_int(at(schedule, "exitState"));
    const std::int64_t n = stop - start;
    const std::int64_t entry = as_int(at(schedule, "entryState"));
    if (n < 1 || entry < start) fail("A ladder choice begins before its entry and ends at its exit");
    const Object& original = fields(at(schedule, "trace"));
    const Object& vertical = fields(at(original, "vertical"));
    const auto at_tick = [&](const char* key, std::int64_t t) { return items(at(original, key)).at(static_cast<std::size_t>(t)); };
    const Value* previous = get(vertical, "previousHorizontalCollision");
    const Value initial = object({{"position", at_tick("position", start)},
                                  {"velocity", at_tick("velocity", start)},
                                  {"onGround", at_tick("onGround", start)},
                                  {"previousHorizontalCollision",
                                   start ? at_tick("hit", start - 1) : (previous ? *previous : boolean(false))}});
    Array finite;
    Array own = climb_contacts(schedule, fields(at(event, "wall")));
    if (const Value* events = get(schedule, "contactEvents"))
        for (const Value& e : items(*events)) own.push_back(e);
    for (const Value& c : own) {
        const std::int64_t offset = as_int(at(fields(c), "offset"));
        if (start <= offset && offset < stop) finite.push_back(object(with(fields(c), "offset", integer_value(offset - start))));
    }
    Array ladder, hits;
    for (std::int64_t t = start; t <= stop; ++t) ladder.push_back(boolean(entry <= t && t < stop));
    for (std::int64_t t = 0; t < n; ++t)
        hits.push_back(boolean(std::any_of(finite.begin(), finite.end(), [&](const Value& c) {
            return as_text(at(fields(c), "axis")) != "Y" && as_int(at(fields(c), "offset")) == t;
        })));
    Array contacts;
    for (const Value& c : items(at(vertical, "contacts"))) {
        const std::int64_t state = as_int(at(fields(c), "state"));
        if (start < state && state <= stop) contacts.push_back(object(with(fields(c), "state", integer_value(state - start))));
    }
    const Array jumps = slice(items(at(vertical, "jumpVelocity")), start, stop);
    const Value trace_value = codec::encode(trace_ladder_schedule(
        initial_y_state(initial), flag_list(array(ladder), "ladder"),
        flag_list(array(slice(items(at(schedule, "sneak")), start, stop)), "Sneak"), flag_list(array(hits), "hit"),
        impulse_list(array(jumps), jumps.size()), vertical_contacts_from_value(array(contacts)), flt(.005)));
    const Object& trace = fields(trace_value);
    if (as_text(at(trace, "status")) == "invalid") return kNull;
    Object local = event;
    Object s = schedule;
    put(s, "ticks", integer_value(n));
    put(s, "entryState", integer_value(entry - start));
    put(s, "exitState", integer_value(n));
    put(s, "ladderTicks", array(ladder));
    put(s, "sneak", at(trace, "sneak"));
    put(s, "trace", trace_value);
    put(s, "hit", array(slice(items(at(schedule, "hit")), start, stop)));
    put(s, "postExitTicks", integer_value(0));
    for (const char* key : {"generatedUnits", "movementUnits"}) erase(s, key);
    for (const char* key : {"climbWindow", "stopInputs"})
        if (const Value* ticks = get(s, key); ticks && !is_null(*ticks)) {
            Array shifted;
            for (const Value& t : items(*ticks)) shifted.push_back(integer_value(as_int(t) - start));
            put(s, key, array(shifted));
        }
    put(local, "schedule", object(s));
    const Object profile = profile_from_trace(trace, finite, std::nullopt);
    const std::vector<MovementUnit> program_units =
        overlay_program(movement_program(n, Array{object(local)}), profile_program(profile_timeline(profile)));
    std::pair<Array, Array> owned;
    try {
        auto [contacts, units] = own_ceiling_contacts(contact_events_from_value(array(finite)), program_units);
        owned = {items(codec::encode(contacts)), items(codec::encode(units))};
    } catch (const std::invalid_argument&) {
        return kNull;
    }
    Array kept, ceilings;
    for (const Value& e : owned.first) {
        if (!is_text(get_or_null(fields(e), "role"), "climb")) kept.push_back(e);
        if (is_text(get_or_null(fields(e), "effect"), "ladder_ceiling")) ceilings.push_back(e);
    }
    put(s, "contactEvents", array(kept));
    put(s, "ladderCeilingEvents", array(ceilings));
    put(local, "schedule", object(std::move(s)));
    const std::string kind = truthy_count(items(at(trace, "climbRefreshed"))) ? "ladder_climb" : "ladder_fall";
    return movement_choice_value(kind, initial, trace, owned.first, owned.second, {object(std::move(local))});
}

Array ladder_choices(const LadderContext& context, const std::string& kind, LadderPools& pools, Array& records) {
    const Scene& scene = *context.scene;
    const CollisionScene& collision = scene.collision_scene.value();
    Array solids;
    for (const Box& solid : collision.solids) solids.push_back(to_value(solid));
    const std::optional<std::vector<BlockCell>>& cells = scene.climbable_cells ? scene.climbable_cells : collision.ladders;
    const std::vector<LadderRegion> regions = ladder_regions(cells.value_or(std::vector<BlockCell>{}));
    const Value settings_value = scene.ladder_search.value_or(object({}));
    const Object& settings = fields(settings_value);
    const auto setting = [&](const char* key, std::int64_t fallback) {
        const Value* v = get(settings, key);
        return v ? as_int(*v) : fallback;
    };
    const std::int64_t horizon = std::min(context.max_inputs.value_or(200), setting("maxInputs", 200));
    if (horizon < 1) return {};
    if (kind == "ladder_fall" && setting("minClimbInputs", 0)) return {};
    const Support* goal = nullptr;
    for (const Support& b : scene.blocks)
        if (b.id == scene.goal_block) {
            goal = &b;
            break;
        }
    if (!goal) fail("No goal block");
    const Region& bounds = goal->bounds;
    const std::array<Num, 2> toward{flt((bounds[0].value + bounds[1].value) / 2),
                                    flt((bounds[2].value + bounds[3].value) / 2)};
    Array out;
    for (const LadderRegion& typed_region : regions) {
        const Value region = codec::encode(typed_region);
        if (context.region_allowed && !context.region_allowed(region)) continue;
        const Object& column = fields(region);
        for (const ClimbWall& typed_wall : movement_contexts(typed_region, collision.solids, true)) {
            if (context.check_budget) context.check_budget();
            const Value wall_value = codec::encode(typed_wall);
            const Object& wall = fields(wall_value);
            const Value faces = codec::encode(entry_channels(typed_region, typed_wall));
            const std::int64_t max_entry =
                std::min(context.max_entry_inputs.value_or(setting("maxEntryInputs", 14)), horizon - 1);
            for (const bool inside : {false, true}) {
                const Value state = !is_null(context.program) ? boundary_value(context.program, inside)
                                                              : scalar_initial(context.state);
                const double y = num(at(fields(state), "position")).value;
                if (inside && !(num(at(column, "minY")).value <= y && y < num(at(column, "maxY")).value)) continue;
                Array entries;
                std::map<std::string, Value> channels;
                for (const Value& f : items(faces)) {
                    const std::vector<std::int64_t> ticks = [&] {
                        std::vector<std::int64_t> out_ticks;
                        if (inside) out_ticks.push_back(0);
                        else
                            for (std::int64_t t = 1; t <= max_entry; ++t) out_ticks.push_back(t);
                        return out_ticks;
                    }();
                    for (const std::int64_t t : ticks) {
                        const std::string channel = as_text(at(fields(f), "channel")) + "@" + std::to_string(t);
                        entries.push_back(object({{"family", at(fields(f), "family")},
                                                  {"channel", text(channel)},
                                                  {"firstCandidateState", integer_value(t)}}));
                        channels.insert_or_assign(channel, f);
                    }
                }
                if (entries.empty()) continue;
                const bool on_ground = is_truthy(at(fields(state), "onGround"));
                for (const bool jumping : on_ground ? std::vector<bool>{true, false} : std::vector<bool>{false}) {
                    const std::string key = dumps(array({at(column, "id"), at(wall, "axis"), at(wall, "direction"),
                                                         at(wall, "plane"), boolean(inside), boolean(jumping)}),
                                                  false, true);
                    if (!pools.by_key.count(key)) {
                        Object request{{"version", integer_value(1)},
                                       {"initial", state},
                                       {"region", object({{"minY", at(column, "minY")}, {"maxY", at(column, "maxY")}})},
                                       {"entries", array(Array(entries.begin(), entries.begin() + std::min<std::ptrdiff_t>(64, static_cast<std::ptrdiff_t>(entries.size()))))},
                                       {"finishAtExit", boolean(true)},
                                       {"jumpAtStart", boolean(jumping)},
                                       {"allowPrimaryClimb", boolean(!is_text(get_or_null(wall, "mode"), "fall_only"))},
                                       {"maxInputs", integer_value(horizon)},
                                       {"entryDelay", integer_value(0)},
                                       {"maxSkeletons", integer_value(setting("maxSkeletons", 2048))},
                                       {"maxSchedules", integer_value(setting("maxSchedules", 2000))},
                                       {"maxMaskWork", integer_value(setting("maxMaskWork", 30000))}};
                        for (const auto& [k, v] : context.ladder_request) put(request, k, v);
                        const Value request_value = object(std::move(request));
                        Object pool = fields(generate_ladder_schedules(
                            request_value, {context.stops.deadline_passed, context.stops.cancelled}));
                        const std::int64_t variants = setting("maxContactVariants", 16);
                        if (variants) {
                            const Value mixed = mixed_schedule_pool(request_value, solids, items(at(pool, "schedules")),
                                                                    variants, setting("maxMixedContacts", 3), context.stops);
                            Array schedules = items(at(pool, "schedules"));
                            for (const Value& m : items(at(fields(mixed), "schedules"))) schedules.push_back(m);
                            put(pool, "schedules", array(schedules));
                            Object rest;
                            for (const auto& [k, v] : fields(mixed))
                                if (k != "schedules") rest.emplace_back(k, v);
                            put(pool, "mixedContacts", object(std::move(rest)));
                        }
                        Object record{{"type", text("ladder")}, {"region", at(column, "id")}};
                        for (const auto& [k, v] : pool)
                            if (k != "schedules" && k != "timingGroups") put(record, k, v);
                        records.push_back(object(std::move(record)));
                        pools.by_key.emplace(key, object(std::move(pool)));
                    }
                    const Object& pool = fields(pools.by_key.at(key));
                    std::vector<std::pair<std::tuple<std::int64_t, std::int64_t, std::int64_t>, Value>> ranked;
                    for (const Value& s : items(at(pool, "schedules"))) {
                        const Object& schedule = fields(s);
                        ranked.push_back({{as_int(at(schedule, "ticks")), as_int(at(schedule, "entryState")),
                                           truthy_count(items(at(schedule, "sneak")))},
                                          s});
                    }
                    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
                    Array sorted;
                    for (auto& [k, s] : ranked) sorted.push_back(std::move(s));
                    const Array schedules = interleave_families(
                        sorted,
                        [](const Value& s) {
                            return dumps(array({at(fields(s), "entryState"), at(fields(s), "exitKind")}), false, true);
                        },
                        [](const Value& s) { return dumps(at(fields(s), "entryChannel"), false, true); });
                    for (const Value& s : schedules) {
                        const Object& schedule = fields(s);
                        if (truthy_count(items(at(schedule, "hit"))) < setting("minClimbInputs", 0)) continue;
                        const bool climbing = truthy_count(items(at(fields(at(schedule, "trace")), "climbRefreshed"))) > 0;
                        if ((climbing ? "ladder_climb" : "ladder_fall") != kind) continue;
                        const auto channel = channels.find(as_text(at(schedule, "entryChannel")));
                        if (channel == channels.end()) continue;
                        try {
                            climb_contacts(schedule, wall);
                        } catch (const std::invalid_argument&) {
                            continue;
                        }
                        const Value exits = codec::encode(exit_faces(typed_region, toward));
                        for (const Value& face : items(exits)) {
                            const Value choice = ladder_event_choice(object({{"schedule", s},
                                                                             {"column", region},
                                                                             {"wall", wall_value},
                                                                             {"entryFace", channel->second},
                                                                             {"exitFace", face}}));
                            if (is_truthy(choice)) out.push_back(choice);
                        }
                    }
                }
            }
        }
    }
    return out;
}

}  // namespace pkc
