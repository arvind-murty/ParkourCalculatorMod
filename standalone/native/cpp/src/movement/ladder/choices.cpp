#include "pkc/movement/ladder/choices.hpp"
#include "choices_internal.hpp"

#include <algorithm>
#include <set>
#include <tuple>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kBodyHeight = f32(1.8);  // the player's height

int axis_index(const std::string& axis) { return axis == "X" ? 0 : axis == "Y" ? 1 : 2; }

template <class T>
std::vector<T> slice(const std::vector<T>& values, std::int64_t start, std::int64_t stop) {  // values[start:stop]
    const auto size = static_cast<std::int64_t>(values.size());
    start = std::clamp<std::int64_t>(start, 0, size);
    stop = std::clamp<std::int64_t>(stop, start, size);
    return std::vector<T>(values.begin() + start, values.begin() + stop);
}

std::int64_t true_count(const std::vector<bool>& flags) { return std::count(flags.begin(), flags.end(), true); }

// An event's input slot (offset, axis, plane, direction), numbers by value.
std::tuple<std::int64_t, std::string, double, std::int64_t> event_slot(const ContactEvent& event) {
    if (!event.plane) fail("A contact event needs its plane");
    return {event.offset, event.axis, event.plane->value, event.direction};
}

std::vector<ContactEvent> without_state(std::vector<ContactEvent> events) {
    for (ContactEvent& e : events) e.state.reset();
    return events;
}

}  // namespace

std::optional<MovementChoice> ladder_choice(const std::string& kind, const ScalarState& initial, const Trace& trace,
                                            std::vector<ContactEvent> contacts, std::vector<MovementUnit> units,
                                            std::vector<LadderEvent> ladder_events) {
    if (trace.status == "invalid") return std::nullopt;
    MovementChoice choice;
    choice.profile = assemble_profile(trace, std::move(contacts), {}, {}, std::move(units), "post", {});
    choice.profile.constraint_owners = std::vector<std::int64_t>{};
    const std::vector<MovementUnit>& generated = choice.profile.generated_units;
    const auto unit =
        std::find_if(generated.begin(), generated.end(), [&](const MovementUnit& u) { return u.type == kind; });
    if (unit == generated.end()) fail("A movement choice must contain its owning type");
    choice.unit = *unit;
    choice.units = generated;
    choice.initial = initial;
    choice.ladder_events = std::move(ladder_events);
    choice.interaction = kind != "normal";
    return choice;
}

std::vector<ContactEvent> climb_contacts(const std::vector<bool>& hit, const Trace& trace, const ClimbWall& wall) {
    std::vector<ContactEvent> contacts;
    for (std::size_t t = 0; t < hit.size(); ++t) {
        if (!hit[t]) continue;
        const double y = trace.position.at(t + 1).value;
        const auto part = std::find_if(wall.parts.begin(), wall.parts.end(), [&](const WallPart& p) {
            return y < p.box[4].value && y + kBodyHeight > p.box[1].value;
        });
        if (part == wall.parts.end()) fail("Climb hit has no finite face");
        ContactEvent contact;
        contact.leg = 0;
        contact.offset = static_cast<std::int64_t>(t);
        contact.axis = wall.axis;
        contact.plane = wall.plane;
        contact.direction = wall.direction;
        contact.boxes = std::vector<Box>{part->box};
        contact.surface = Nullable<std::string>{};
        contact.regions = std::vector<Region>{expanded_face(part->box, axis_index(wall.axis), flt(kSolverMargin))};
        contact.role = "climb";
        contacts.push_back(std::move(contact));
    }
    return contacts;
}

std::optional<LadderSchedule> with_contacts(const LadderSchedule& schedule, const std::vector<ContactEvent>& extra,
                                            const LadderRegion& column, const ClimbWall& wall,
                                            const std::optional<Num>& target_top, std::int64_t max_inputs) {
    LadderSchedule s = schedule;
    if (!target_top) max_inputs = s.exit_state;
    std::vector<ContactEvent> selected;
    try {
        std::vector<ContactEvent> base = climb_contacts(s.hit, s.trace, wall);
        base.insert(base.end(), s.contact_events.begin(), s.contact_events.end());
        std::set<std::tuple<std::int64_t, std::string, double, std::int64_t>> original;
        for (const ContactEvent& e : base) original.insert(event_slot(e));
        if (std::all_of(extra.begin(), extra.end(),
                        [&](const ContactEvent& e) { return original.count(event_slot(e)) > 0; }))
            return std::nullopt;
        base.insert(base.end(), extra.begin(), extra.end());
        selected = merge_contact_events(std::move(base));
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    const Trace& trace = s.trace;
    ContactProfileOptions options;
    options.max_inputs = max_inputs;
    options.ladder = s.ladder_ticks;
    options.sneak = s.sneak;
    options.initial_velocity = trace.velocity.at(0);
    options.initial_ground = trace.on_ground.at(0);
    options.jump_at_start = trace.vertical.jump_velocity.at(0).value.has_value();
    options.min_landing_state = s.exit_state;
    const std::optional<Profile> profile = contact_profile(trace.position.at(0), target_top, selected, options);
    if (!profile) return std::nullopt;
    const std::int64_t n = profile->duration;
    const std::vector<Num>& ys = profile->position;
    const double min_y = static_cast<double>(column.min_y), max_y = static_cast<double>(column.max_y);
    for (std::size_t t = 0; t < std::min(ys.size(), profile->ladder_ticks.size()); ++t)
        if (profile->ladder_ticks[t] && !(min_y <= ys[t].value && ys[t].value < max_y)) return std::nullopt;
    if (s.exit_state > n ||
        !exit_matches(s.exit_kind, ys.at(static_cast<std::size_t>(s.exit_state)).value, min_y, max_y))
        return std::nullopt;
    std::vector<bool> actual;
    for (std::int64_t t = 0; t < n; ++t)
        actual.push_back(std::any_of(selected.begin(), selected.end(),
                                     [&](const ContactEvent& e) { return e.axis != "Y" && e.offset == t; }));
    TraceOptions landing;
    landing.stop_on_landing = true;
    Trace traced = trace_ladder_schedule(
        ScalarState{profile->grounded.at(0), ys.at(0), false, profile->velocity.at(0)}, profile->ladder_ticks,
        profile->sneak, actual, jump_impulses(profile->jump), profile->contacts, flt(.005), landing);
    if (traced.status != (target_top ? "landed" : "simulated")) return std::nullopt;
    s.hit.resize(static_cast<std::size_t>(n), false);
    std::vector<ContactEvent> kept;
    for (ContactEvent& e : selected)
        if (e.role != "climb") kept.push_back(std::move(e));
    s.ticks = n;
    s.sneak = profile->sneak;
    s.ladder_ticks = profile->ladder_ticks;
    s.trace = std::move(traced);
    s.post_exit_ticks = n - s.exit_state;
    s.terminal = target_top ? "landed" : "airborne";
    s.contact_events = without_state(std::move(kept));
    try {
        s.movement_units = ladder_units(s, column.id);
        return own_schedule_ceilings(std::move(s), column.id);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
}

std::optional<MovementChoice> ladder_event_choice(const LadderEvent& event, std::int64_t start) {
    const LadderSchedule& schedule = event.schedule;
    const std::int64_t stop = schedule.exit_state, n = stop - start, entry = schedule.entry_state;
    if (n < 1 || entry < start) fail("A ladder choice begins before its entry and ends at its exit");
    const Trace& original = schedule.trace;
    const VerticalTrace& vertical = original.vertical;
    const auto at_start = static_cast<std::size_t>(start);
    const ScalarState initial{original.on_ground.at(at_start), original.position.at(at_start),
                              start ? original.hit.at(at_start - 1) : vertical.previous_horizontal_collision,
                              original.velocity.at(at_start)};
    std::vector<ContactEvent> own = climb_contacts(schedule.hit, schedule.trace, event.wall);
    own.insert(own.end(), schedule.contact_events.begin(), schedule.contact_events.end());
    std::vector<ContactEvent> finite;
    for (ContactEvent c : own)
        if (start <= c.offset && c.offset < stop) {
            c.offset -= start;
            finite.push_back(std::move(c));
        }
    std::vector<bool> ladder, hits;
    for (std::int64_t t = start; t <= stop; ++t) ladder.push_back(entry <= t && t < stop);
    for (std::int64_t t = 0; t < n; ++t)
        hits.push_back(std::any_of(finite.begin(), finite.end(),
                                   [&](const ContactEvent& c) { return c.axis != "Y" && c.offset == t; }));
    std::vector<VerticalContact> contacts;
    for (VerticalContact c : vertical.contacts)
        if (start < c.state && c.state <= stop) {
            c.state -= start;
            contacts.push_back(std::move(c));
        }
    Trace trace = trace_ladder_schedule(initial, ladder, slice(schedule.sneak, start, stop), hits,
                                        slice(vertical.jump_velocity, start, stop), contacts, flt(.005));
    if (trace.status == "invalid") return std::nullopt;
    LadderEvent local = event;
    LadderSchedule& s = local.schedule;
    s.ticks = n;
    s.entry_state = entry - start;
    s.exit_state = n;
    s.ladder_ticks = ladder;
    s.sneak = trace.sneak;
    s.trace = trace;
    s.hit = slice(schedule.hit, start, stop);
    s.post_exit_ticks = 0;
    s.generated_units.reset();
    s.movement_units.reset();
    if (s.climb_window && s.climb_window->value)
        for (std::int64_t& t : *s.climb_window->value) t -= start;
    if (s.stop_inputs)
        for (std::int64_t& t : *s.stop_inputs) t -= start;
    const Profile profile = assemble_profile(trace, finite, {}, {}, {}, "post", {});
    const std::vector<MovementUnit> program_units =
        overlay_program(movement_program(n, std::vector<LadderEvent>{local}), profile_units(profile));
    std::vector<ContactEvent> owned_contacts;
    std::vector<MovementUnit> owned_units;
    try {
        std::tie(owned_contacts, owned_units) = own_ceiling_contacts(finite, program_units);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    std::vector<ContactEvent> kept, ceilings;
    for (const ContactEvent& e : owned_contacts) {
        if (e.role != "climb") kept.push_back(e);
        if (e.effect == "ladder_ceiling") ceilings.push_back(e);
    }
    s.contact_events = std::move(kept);
    s.ladder_ceiling_events = std::move(ceilings);
    const std::string kind = true_count(trace.climb_refreshed) ? "ladder_climb" : "ladder_fall";
    return ladder_choice(kind, initial, trace, std::move(owned_contacts), std::move(owned_units), {std::move(local)});
}

std::vector<MovementChoice> ladder_choices(const LadderContext& context, const std::string& kind, LadderPools& pools,
                                           std::vector<LadderPoolRecord>& records) {
    const Scene& scene = *context.scene;
    const CollisionScene& collision = scene.collision_scene.value();
    const std::vector<Box>& solids = collision.solids;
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
    const auto goal = std::find_if(scene.blocks.begin(), scene.blocks.end(),
                                   [&](const Support& b) { return b.id == scene.goal_block; });
    if (goal == scene.blocks.end()) fail("No goal block");
    const Region& bounds = goal->bounds;
    const std::array<Num, 2> toward{flt((bounds[0].value + bounds[1].value) / 2),
                                    flt((bounds[2].value + bounds[3].value) / 2)};
    std::vector<MovementChoice> out;
    for (const LadderRegion& region : regions) {
        if (context.region_allowed && !context.region_allowed(region)) continue;
        for (const ClimbWall& wall : movement_contexts(region, solids, true)) {
            if (context.check_budget) context.check_budget();
            const std::vector<LadderFace> faces = entry_channels(region, wall);
            const std::int64_t max_entry =
                std::min(context.max_entry_inputs.value_or(setting("maxEntryInputs", 14)), horizon - 1);
            for (const bool inside : {false, true}) {
                const ScalarState state = context.program ? boundary_state(*context.program, inside) : context.state;
                const double y = state.position.value;
                if (inside && !(static_cast<double>(region.min_y) <= y && y < static_cast<double>(region.max_y)))
                    continue;
                Array entries;
                std::map<std::string, LadderFace> channels;
                for (const LadderFace& f : faces) {
                    std::vector<std::int64_t> ticks;
                    if (inside) {
                        ticks.push_back(0);
                    } else {
                        for (std::int64_t t = 1; t <= max_entry; ++t) ticks.push_back(t);
                    }
                    for (const std::int64_t t : ticks) {
                        const std::string channel = f.channel.value() + "@" + std::to_string(t);
                        entries.push_back(object({{"family", text(f.family.value())},
                                                  {"channel", text(channel)},
                                                  {"firstCandidateState", integer_value(t)}}));
                        channels.insert_or_assign(channel, f);
                    }
                }
                if (entries.empty()) continue;
                for (const bool jumping : state.on_ground ? std::vector<bool>{true, false} : std::vector<bool>{false}) {
                    const std::string key =
                        dumps(array({text(region.id), text(wall.axis), integer_value(wall.direction),
                                     codec::encode(wall.plane), boolean(inside), boolean(jumping)}),
                              false, true);
                    if (!pools.by_key.count(key)) {
                        if (entries.size() > 64) entries.resize(64);
                        Object request{{"version", integer_value(1)},
                                       {"initial", codec::encode(state)},
                                       {"region", object({{"minY", integer_value(region.min_y)},
                                                          {"maxY", integer_value(region.max_y)}})},
                                       {"entries", array(entries)},
                                       {"finishAtExit", boolean(true)},
                                       {"jumpAtStart", boolean(jumping)},
                                       {"allowPrimaryClimb", boolean(wall.mode != "fall_only")},
                                       {"maxInputs", integer_value(horizon)},
                                       {"entryDelay", integer_value(0)},
                                       {"maxSkeletons", integer_value(setting("maxSkeletons", 2048))},
                                       {"maxSchedules", integer_value(setting("maxSchedules", 2000))},
                                       {"maxMaskWork", integer_value(setting("maxMaskWork", 30000))}};
                        for (const auto& [k, v] : context.ladder_request) put(request, k, v);
                        const LadderRequest prepared = prepare_ladder_request(object(std::move(request)));
                        LadderSchedules generated = generate_ladder_schedules(
                            prepared, {context.stops.deadline_passed, context.stops.cancelled});
                        LadderPool pool{std::move(generated.schedules), std::move(generated.run), std::nullopt};
                        if (const std::int64_t variants = setting("maxContactVariants", 16)) {
                            MixedSchedulePool mixed =
                                mixed_schedule_pool(prepared, solids, pool.schedules, variants,
                                                    setting("maxMixedContacts", 3), context.stops);
                            for (LadderSchedule& m : mixed.schedules) pool.schedules.push_back(std::move(m));
                            mixed.schedules.clear();
                            pool.mixed = std::move(mixed);
                        }
                        records.push_back({region.id, pool.run, pool.mixed});
                        pools.by_key.emplace(key, std::move(pool));
                    }
                    const LadderPool& pool = pools.by_key.at(key);
                    std::vector<std::pair<std::tuple<std::int64_t, std::int64_t, std::int64_t>, const LadderSchedule*>>
                        ranked;
                    for (const LadderSchedule& s : pool.schedules)
                        ranked.push_back({{s.ticks, s.entry_state, true_count(s.sneak)}, &s});
                    std::stable_sort(ranked.begin(), ranked.end(),
                                     [](const auto& a, const auto& b) { return a.first < b.first; });
                    std::vector<const LadderSchedule*> sorted;
                    for (const auto& [k, s] : ranked) sorted.push_back(s);
                    const std::vector<const LadderSchedule*> schedules = interleave_families<const LadderSchedule*>(
                        sorted,
                        [](const LadderSchedule* const& s) {
                            return std::to_string(s->entry_state) + "|" + s->exit_kind;
                        },
                        [](const LadderSchedule* const& s) { return s->entry_channel; });
                    for (const LadderSchedule* s : schedules) {
                        if (true_count(s->hit) < setting("minClimbInputs", 0)) continue;
                        const bool climbing = true_count(s->trace.climb_refreshed) > 0;
                        if ((climbing ? "ladder_climb" : "ladder_fall") != kind) continue;
                        const auto channel = channels.find(s->entry_channel);
                        if (channel == channels.end()) continue;
                        try {
                            climb_contacts(s->hit, s->trace, wall);
                        } catch (const std::invalid_argument&) {
                            continue;
                        }
                        for (const LadderFace& face : exit_faces(region, toward))
                            if (std::optional<MovementChoice> choice =
                                    ladder_event_choice({std::nullopt, *s, region, wall, channel->second, face}))
                                out.push_back(std::move(*choice));
                    }
                }
            }
        }
    }
    return out;
}

}  // namespace pkc
