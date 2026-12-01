#include "pkc/movement/ladder/episodes.hpp"

#include <algorithm>
#include <set>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

bool horizontal_contact_at(const Array& contacts, std::int64_t t) {
    return std::any_of(contacts.begin(), contacts.end(), [&](const Value& e) {
        return as_text(at(fields(e), "axis")) != "Y" && as_int(at(fields(e), "offset")) == t;
    });
}

Array flag_values(const std::vector<bool>& values, std::size_t count) {
    Array out;
    for (std::size_t t = 0; t < count; ++t) out.push_back(boolean(values.at(t)));
    return out;
}

}  // namespace

Value compose_ladder_episodes(const Value& source_top, const Value& target_top, const Value& episodes_value,
                              const EpisodeOptions& options) {
    std::int64_t max_inputs = integer(integer_value(options.max_inputs), "maximum inputs", 1, 200);
    if (!is_list(episodes_value) || items(episodes_value).empty()) fail("Supply ladder episodes");
    const Array& episodes = items(episodes_value);
    std::int64_t last_exit = 0;
    for (const Value& e : episodes) last_exit = std::max(last_exit, as_int(at(fields(e), "exitState")));
    if (is_null(target_top)) max_inputs = last_exit;
    std::vector<bool> ladder(static_cast<std::size_t>(max_inputs + 1), false), climbing(static_cast<std::size_t>(max_inputs), false);
    Array selected = options.contacts;
    std::vector<std::pair<const Object*, std::vector<bool>>> templates;
    std::set<std::string> region_ids;
    for (const Value& episode_value : episodes) {
        const Object& episode = fields(episode_value);
        const Value& exit_value = at(episode, "exitState");
        at(episode, "column");
        at(episode, "wall");
        const std::int64_t e = integer(at(episode, "entryState"), "entry state", 0, max_inputs - 1);
        const std::int64_t x = integer(exit_value, "exit state", e + 1, max_inputs);
        const std::string id = dumps(at(fields(at(episode, "column")), "id"), false, true);
        if (region_ids.count(id)) fail("Same-region re-entry remains outside this family");
        region_ids.insert(id);
        if (std::any_of(ladder.begin() + e, ladder.begin() + x, [](bool v) { return v; })) fail("Ladder episodes overlap");
        std::fill(ladder.begin() + e, ladder.begin() + x, true);
        std::vector<bool> local(static_cast<std::size_t>(max_inputs), false);
        for (const Value& tick_value : items(at(episode, "hitInputs"))) {
            const std::int64_t tick = integer(tick_value, "climb input", std::max<std::int64_t>(0, e - 1), x - 2);
            local[static_cast<std::size_t>(tick)] = climbing[static_cast<std::size_t>(tick)] = true;
        }
        templates.emplace_back(&episode, std::move(local));
    }
    Array flags, vertical;
    for (std::int64_t t = 0; t < max_inputs; ++t)
        flags.push_back(boolean(climbing[static_cast<std::size_t>(t)] || horizontal_contact_at(options.contacts, t)));
    for (const Value& e : options.contacts) {
        const Object& event = fields(e);
        if (as_text(at(event, "axis")) != "Y") continue;
        Object row{{"state", integer_value(as_int(at(event, "offset")) + 1)}, {"plane", at(event, "plane")},
                   {"direction", at(event, "direction")}};
        const Value& role = get_or_null(event, "role");
        if (std::holds_alternative<std::string>(role.data) && as_text(role) == "step") put(row, "step", boolean(true));
        vertical.push_back(object(std::move(row)));
    }
    Array sneak;
    if (!is_null(options.sneak)) {
        const Array& given = items(options.sneak);
        sneak.assign(given.begin(), given.begin() + std::min<std::ptrdiff_t>(max_inputs, static_cast<std::ptrdiff_t>(given.size())));
    }
    while (static_cast<std::int64_t>(sneak.size()) < max_inputs) sneak.push_back(boolean(false));
    const Value velocity = is_null(options.initial_velocity) ? real(-kGravity * kYDrag) : options.initial_velocity;
    const Value initial = object({{"position", source_top}, {"velocity", velocity}, {"onGround", boolean(options.initial_ground)}});
    Array jump{options.jump_at_start ? real(f32(.42)) : kNull};
    for (std::int64_t t = 1; t < max_inputs; ++t) jump.push_back(kNull);
    TraceOptions preview_options;
    if (!is_null(target_top)) preview_options.target_top = num(target_top);
    preview_options.min_landing_state = last_exit;
    preview_options.stop_on_landing = true;
    const Trace preview = trace_ladder_schedule(
        initial_y_state(initial), ladder, flag_list(array(sneak), "Sneak"), flag_list(array(flags), "hit"),
        impulse_list(array(jump), jump.size()), vertical_contacts_from_value(array(vertical)), flt(.005),
        preview_options);
    const char* expected = is_null(target_top) ? "simulated" : "landed";
    if (preview.status != expected) return kNull;
    const auto preview_ticks = static_cast<std::size_t>(preview.ticks);
    for (const auto& [episode, local] : templates) {
        try {
            const std::vector<bool> hit(local.begin(), local.begin() + std::min(preview_ticks, local.size()));
            for (const ContactEvent& climb :
                 climb_contacts(hit, preview, codec::from_value<ClimbWall>(at(*episode, "wall"), "wall")))
                selected.push_back(codec::encode(climb));
        } catch (const std::invalid_argument&) {
            return kNull;
        }
    }
    ContactProfileOptions profile_options;
    profile_options.max_inputs = max_inputs;
    profile_options.ladder = ladder;
    profile_options.sneak = flag_list(array(sneak), "Sneak");
    profile_options.initial_velocity = num(velocity);
    profile_options.initial_ground = options.initial_ground;
    profile_options.jump_at_start = options.jump_at_start;
    profile_options.min_landing_state = last_exit;
    const std::optional<Profile> contact = contact_profile(
        num(source_top), is_null(target_top) ? std::nullopt : std::optional(num(target_top)),
        contact_events_from_value(array(selected)), profile_options);
    if (!contact) return kNull;
    Object profile{{"duration", integer_value(contact->duration)},
                   {"landingPhase", text(contact->landing_phase)},
                   {"position", codec::encode(contact->position)},
                   {"velocity", codec::encode(contact->velocity)},
                   {"grounded", codec::encode(contact->grounded)},
                   {"contacts", codec::encode(contact->contacts)},
                   {"jump", codec::encode(contact->jump)},
                   {"sneak", codec::encode(contact->sneak)},
                   {"ladderTicks", codec::encode(contact->ladder_ticks)},
                   {"contactEvents", codec::encode(contact->contact_events)}};
    const std::int64_t n = as_int(at(profile, "duration"));
    Array hits, profile_jump;
    for (std::int64_t t = 0; t < n; ++t)
        hits.push_back(boolean(climbing.at(static_cast<std::size_t>(t)) || horizontal_contact_at(options.contacts, t)));
    for (const Value& j : items(at(profile, "jump"))) profile_jump.push_back(is_truthy(j) ? real(f32(.42)) : kNull);
    TraceOptions landing;
    landing.stop_on_landing = true;
    const Value trace_value = codec::encode(trace_ladder_schedule(
        initial_y_state(initial), flag_list(at(profile, "ladderTicks"), "ladder"),
        flag_list(at(profile, "sneak"), "Sneak"),
        flag_list(array(hits), "hit"), impulse_list(array(profile_jump), profile_jump.size()),
        vertical_contacts_from_value(at(profile, "contacts")), flt(.005), landing));
    const Object& trace = fields(trace_value);
    const Array& position = items(at(trace, "position"));
    Array events;
    for (const auto& [episode_ptr, local] : templates) {
        const Object& episode = *episode_ptr;
        const std::int64_t e = as_int(at(episode, "entryState")), x = as_int(at(episode, "exitState"));
        const Object& column = fields(at(episode, "column"));
        Array inside;
        for (std::int64_t t = 0; t <= n; ++t) inside.push_back(boolean(e <= t && t < x));
        const double min_y = num(at(column, "minY")).value, max_y = num(at(column, "maxY")).value;
        for (std::size_t t = 0; t < std::min(position.size(), inside.size()); ++t) {
            const double y = num(position[t]).value;
            if (is_truthy(inside[t]) && !(min_y <= y && y < max_y)) return kNull;
        }
        const Value* kind_value = get(episode, "exitKind");
        const std::string kind = kind_value ? as_text(*kind_value) : "side";
        if (!exit_matches(kind, num(position.at(static_cast<std::size_t>(x))).value, num(at(column, "minY")).value,
                          num(at(column, "maxY")).value))
            return kNull;
        const Object& entry_face = fields(at(episode, "entryFace"));
        Object s{{"ticks", integer_value(n)},
                 {"entryState", integer_value(e)},
                 {"exitState", integer_value(x)},
                 {"exitKind", text(kind)},
                 {"entryFamily", at(entry_face, "family")},
                 {"entryChannel", at(entry_face, "channel")},
                 {"entryDelay", integer_value(0)},
                 {"hit", array(flag_values(local, std::min(static_cast<std::size_t>(n), local.size())))},
                 {"sneak", at(profile, "sneak")},
                 {"ladderTicks", array(inside)},
                 {"trace", trace_value},
                 {"postExitTicks", integer_value(n - x)},
                 {"firstClampedInput", integer_value(e)},
                 {"exitInput", integer_value(x - 1)},
                 {"lastClimbEligibleInput", integer_value(x - 2)},
                 {"contactEvents", array({})}};
        if (const Value* window = get(episode, "climbWindow"); window && !is_null(*window)) put(s, "climbWindow", *window);
        if (const Value* units = get(episode, "generatedUnits")) put(s, "generatedUnits", *units);
        try {
            climb_contacts(codec::from_value<std::vector<bool>>(at(s, "hit"), "hit"),
                           codec::from_value<Trace>(at(s, "trace"), "trace"),
                           codec::from_value<ClimbWall>(at(episode, "wall"), "wall"));
        } catch (const std::invalid_argument&) {
            return kNull;
        }
        events.push_back(object({{"schedule", object(std::move(s))},
                                 {"column", at(episode, "column")},
                                 {"wall", at(episode, "wall")},
                                 {"entryFace", at(episode, "entryFace")},
                                 {"exitFace", at(episode, "exitFace")}}));
    }
    put(profile, "contactEvents", array(options.contacts));
    Array units;
    try {
        units = items(codec::encode(
            movement_program(n, codec::from_value<std::vector<LadderEvent>>(array(events), "ladderEvents"))));
    } catch (const std::invalid_argument&) {
        return kNull;
    }
    put(profile, "movementUnits", array(units));
    return object({{"profile", object(std::move(profile))},
                   {"ladderEvents", array(events)},
                   {"trace", trace_value},
                   {"movementUnits", array(units)},
                   {"terminal", text(is_null(target_top) ? "airborne" : "landed")},
                   {"episodes", episodes_value}});
}

}  // namespace pkc
