#include "pkc/movement/ladder/episodes.hpp"

#include <algorithm>
#include <set>

#include "../../schema.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/choices.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

bool horizontal_contact_at(const std::vector<ContactEvent>& contacts, std::int64_t t) {
    return std::any_of(contacts.begin(), contacts.end(),
                       [&](const ContactEvent& e) { return e.axis != Axis::y && e.offset == t; });
}

}  // namespace

std::optional<LadderComposition> compose_ladder_episodes(const Num& source_top, const std::optional<Num>& target_top,
                                                         const std::vector<LadderEpisode>& episodes,
                                                         const EpisodeOptions& options) {
    std::int64_t max_inputs = integer(integer_value(options.max_inputs), "maximum inputs", 1, 200);
    if (episodes.empty()) fail("Supply ladder episodes");
    std::int64_t last_exit = 0;
    for (const LadderEpisode& e : episodes) last_exit = std::max(last_exit, e.exit_state);
    if (!target_top) max_inputs = last_exit;
    const auto size = static_cast<std::size_t>(max_inputs);
    std::vector<bool> ladder(size + 1, false), climbing(size, false);
    std::vector<ContactEvent> selected = options.contacts;
    std::vector<std::pair<const LadderEpisode*, std::vector<bool>>> templates;
    std::set<std::string> region_ids;
    for (const LadderEpisode& episode : episodes) {
        const std::int64_t e = integer(integer_value(episode.entry_state), "entry state", 0, max_inputs - 1);
        const std::int64_t x = integer(integer_value(episode.exit_state), "exit state", e + 1, max_inputs);
        if (!region_ids.insert(episode.column.id).second) fail("Same-region re-entry remains outside this family");
        if (std::any_of(ladder.begin() + e, ladder.begin() + x, [](bool v) { return v; })) fail("Ladder episodes overlap");
        std::fill(ladder.begin() + e, ladder.begin() + x, true);
        std::vector<bool> local(size, false);
        for (const std::int64_t tick_value : episode.hit_inputs) {
            const std::int64_t tick =
                integer(integer_value(tick_value), "climb input", std::max<std::int64_t>(0, e - 1), x - 2);
            local[static_cast<std::size_t>(tick)] = climbing[static_cast<std::size_t>(tick)] = true;
        }
        templates.emplace_back(&episode, std::move(local));
    }
    std::vector<bool> flags;
    for (std::int64_t t = 0; t < max_inputs; ++t)
        flags.push_back(climbing[static_cast<std::size_t>(t)] || horizontal_contact_at(options.contacts, t));
    std::vector<VerticalContact> vertical;
    for (const ContactEvent& event : options.contacts) {
        if (event.axis != Axis::y) continue;
        if (!event.plane) fail("A vertical contact event needs its plane");
        VerticalContact row;
        row.state = event.offset + 1;
        row.plane = *event.plane;
        row.direction = event.direction;
        if (event.role == ContactRole::step) row.step = true;
        vertical.push_back(std::move(row));
    }
    std::vector<bool> sneak = options.sneak.value_or(std::vector<bool>{});
    sneak.resize(size, false);
    const Num velocity = options.initial_velocity.value_or(flt(-kGravity * kYDrag));
    const ScalarState initial{options.initial_ground, source_top, false, velocity};
    std::vector<Nullable<Num>> jump(size);
    if (options.jump_at_start && !jump.empty()) jump[0].value = flt(f32(.42));
    TraceOptions preview_options;
    preview_options.target_top = target_top;
    preview_options.min_landing_state = last_exit;
    preview_options.stop_on_landing = true;
    const Trace preview =
        trace_ladder_schedule(initial, ladder, sneak, flags, jump, vertical, flt(.005), preview_options);
    const TraceStatus expected = target_top ? TraceStatus::landed : TraceStatus::simulated;
    if (preview.status != expected) return std::nullopt;
    const auto preview_ticks = static_cast<std::size_t>(preview.ticks);
    for (const auto& [episode, local] : templates) {
        try {
            const std::vector<bool> hit(local.begin(), local.begin() + std::min(preview_ticks, local.size()));
            for (ContactEvent& climb : climb_contacts(hit, preview, episode->wall))
                selected.push_back(std::move(climb));
        } catch (const std::invalid_argument&) {
            return std::nullopt;
        }
    }
    ContactProfileOptions profile_options;
    profile_options.max_inputs = max_inputs;
    profile_options.ladder = ladder;
    profile_options.sneak = sneak;
    profile_options.initial_velocity = velocity;
    profile_options.initial_ground = options.initial_ground;
    profile_options.jump_at_start = options.jump_at_start;
    profile_options.min_landing_state = last_exit;
    std::optional<Profile> profile = contact_profile(source_top, target_top, selected, profile_options);
    if (!profile) return std::nullopt;
    const std::int64_t n = profile->duration;
    std::vector<bool> hits;
    for (std::int64_t t = 0; t < n; ++t)
        hits.push_back(climbing.at(static_cast<std::size_t>(t)) || horizontal_contact_at(options.contacts, t));
    TraceOptions landing;
    landing.stop_on_landing = true;
    Trace trace = trace_ladder_schedule(initial, profile->ladder_ticks, profile->sneak, hits,
                                        jump_impulses(profile->jump), profile->contacts, flt(.005), landing);
    std::vector<LadderEvent> events;
    for (const auto& [episode, local] : templates) {
        const std::int64_t e = episode->entry_state, x = episode->exit_state;
        std::vector<bool> inside;
        for (std::int64_t t = 0; t <= n; ++t) inside.push_back(e <= t && t < x);
        const double min_y = static_cast<double>(episode->column.min_y);
        const double max_y = static_cast<double>(episode->column.max_y);
        for (std::size_t t = 0; t < std::min(trace.position.size(), inside.size()); ++t) {
            const double y = trace.position[t].value;
            if (inside[t] && !(min_y <= y && y < max_y)) return std::nullopt;
        }
        const LadderExitKind kind = episode->exit_kind.value_or(LadderExitKind::side);
        if (!exit_matches(kind, trace.position.at(static_cast<std::size_t>(x)).value, min_y, max_y))
            return std::nullopt;
        LadderSchedule s;
        s.ticks = n;
        s.entry_state = e;
        s.exit_state = x;
        s.exit_kind = kind;
        s.entry_family = episode->entry_face.family.value();
        s.entry_channel = episode->entry_face.channel.value();
        s.entry_delay = 0;
        s.hit.assign(local.begin(), local.begin() + std::min(static_cast<std::size_t>(n), local.size()));
        s.sneak = profile->sneak;
        s.ladder_ticks = inside;
        s.trace = trace;
        s.post_exit_ticks = n - x;
        s.first_clamped_input = e;
        s.exit_input = x - 1;
        s.last_climb_eligible_input.value = x - 2;
        if (episode->climb_window) s.climb_window = Nullable<ClimbWindow>{episode->climb_window};
        s.generated_units = episode->generated_units;
        try {
            climb_contacts(s.hit, s.trace, episode->wall);
        } catch (const std::invalid_argument&) {
            return std::nullopt;
        }
        events.push_back({std::nullopt, std::move(s), episode->column, episode->wall, episode->entry_face,
                          episode->exit_face});
    }
    profile->contact_events = options.contacts;
    std::vector<MovementUnit> units;
    try {
        units = movement_program(n, events);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    profile->generated_units = units;
    return LadderComposition{std::move(*profile), std::move(events), std::move(trace), std::move(units),
                             target_top ? LadderTerminal::landed : LadderTerminal::airborne, episodes};
}

}  // namespace pkc
