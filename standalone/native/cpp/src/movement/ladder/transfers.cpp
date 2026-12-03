#include "pkc/movement/ladder/transfers.hpp"

#include <algorithm>
#include <map>
#include <tuple>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

template <class T>
std::vector<T> padded(const std::vector<T>& values, std::size_t size, T fill) {  // padded with `fill` or cut to `size`
    std::vector<T> out(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(size, values.size())));
    out.resize(size, fill);
    return out;
}

std::int64_t true_count(const std::vector<bool>& flags) { return std::count(flags.begin(), flags.end(), true); }

// The contact signature of `events` as a sortable JSON list of per-event lists.
Value signature_value(const std::vector<ContactEvent>& events) {
    Array parts;
    for (const ContactEvent& e : events)
        parts.push_back(array({integer_value(e.offset), codec::encode(e.axis), integer_value(e.direction),
                               codec::encode(e.plane.value()), codec::encode(e.boxes.value()),
                               codec::encode(e.surface.value_or(Nullable<std::string>{})),
                               codec::encode(e.regions.value()), codec::encode(e.role.value_or(ContactRole::contact)),
                               boolean(false)}));
    std::stable_sort(parts.begin(), parts.end(), [](const Value& a, const Value& b) { return json_compare(a, b) < 0; });
    return array(parts);
}

bool stopped(const ContactStops& stops) {
    return (stops.deadline_passed && stops.deadline_passed()) || (stops.cancelled && stops.cancelled());
}

}  // namespace

LadderEpisode episode_from_event(const LadderEvent& event, std::int64_t offset) {
    const LadderSchedule& s = event.schedule;
    LadderEpisode episode;
    episode.column = event.column;
    episode.wall = event.wall;
    episode.entry_state = offset + s.entry_state;
    episode.exit_state = offset + s.exit_state;
    for (std::size_t t = 0; t < s.hit.size(); ++t)
        if (s.hit[t]) episode.hit_inputs.push_back(offset + static_cast<std::int64_t>(t));
    episode.entry_face = event.entry_face;
    episode.exit_face = event.exit_face;
    episode.exit_kind = s.exit_kind;
    if (s.climb_window && s.climb_window->value)
        episode.climb_window = ClimbWindow{offset + (*s.climb_window->value)[0], offset + (*s.climb_window->value)[1]};
    if (const auto& units = s.generated_units ? s.generated_units : s.movement_units) {
        episode.generated_units.emplace();
        for (const MovementUnit& u : *units)
            if (u.type == MovementType::ladder_climb || u.type == MovementType::ladder_fall ||
                u.type == MovementType::ladder_ceiling) {
                MovementUnit shifted = shifted_unit(u, offset);
                shifted.region = Nullable<std::string>{event.column.id};
                episode.generated_units->push_back(std::move(shifted));
            }
    }
    return episode;
}

std::optional<LadderComposition> open_program(const LadderEvent& event) {
    const LadderSchedule& s = event.schedule;
    const Trace& trace = s.trace;
    EpisodeOptions options;
    options.max_inputs = s.ticks;
    const auto sneak_end = std::min<std::ptrdiff_t>(s.exit_state, static_cast<std::ptrdiff_t>(s.sneak.size()));
    options.sneak = std::vector<bool>(s.sneak.begin(), s.sneak.begin() + sneak_end);
    for (const ContactEvent& e : s.contact_events)
        if (e.offset < s.exit_state) options.contacts.push_back(e);
    options.initial_velocity = trace.velocity.at(0);
    options.initial_ground = trace.on_ground.at(0);
    options.jump_at_start = trace.vertical.jump_velocity.at(0).value.has_value();
    return compose_ladder_episodes(trace.position.at(0), std::nullopt, {episode_from_event(event)}, options);
}

std::optional<LadderComposition> recompose(const LadderComposition& prefix, const std::vector<LadderEpisode>& episodes,
                                           const std::optional<Num>& target_top, std::int64_t max_inputs,
                                           const std::optional<std::vector<bool>>& sneak,
                                           const std::optional<std::vector<ContactEvent>>& contacts) {
    const Trace& trace = prefix.trace;
    EpisodeOptions options;
    options.max_inputs = max_inputs;
    options.sneak = sneak ? *sneak : prefix.profile.sneak;
    options.contacts = contacts ? *contacts : prefix.profile.contact_events;
    options.initial_velocity = trace.velocity.at(0);
    options.initial_ground = trace.on_ground.at(0);
    options.jump_at_start = trace.vertical.jump_velocity.at(0).value.has_value();
    return compose_ladder_episodes(trace.position.at(0), target_top, episodes, options);
}

ContactSeed program_seed(const LadderComposition& program, std::int64_t horizon) {
    const Profile& profile = program.profile;
    const Trace& initial = program.trace;
    const auto size = static_cast<std::size_t>(horizon);
    const std::vector<bool> ladder = padded(profile.ladder_ticks, size + 1, false);
    const ScalarState start{initial.on_ground.at(0), initial.position.at(0),
                            initial.vertical.previous_horizontal_collision, initial.velocity.at(0)};
    TraceOptions landing;
    landing.stop_on_landing = true;
    Trace trace = trace_ladder_schedule(start, ladder, padded(profile.sneak, size, false),
                                        padded(initial.hit, size, false),
                                        jump_impulses(padded(profile.jump, size, false)), profile.contacts,
                                        flt(.005), landing);
    const std::int64_t ticks = trace.ticks;
    const auto ladder_end = std::min<std::ptrdiff_t>(ticks + 1, static_cast<std::ptrdiff_t>(ladder.size()));
    return {ticks, std::move(trace), std::vector<bool>(ladder.begin(), ladder.begin() + ladder_end), {}};
}

LadderExtensions append_ladder_programs(const LadderComposition& prefix, const LadderRegion& column,
                                        const ClimbWall& wall, const AppendOptions& options,
                                        const ContactStops& stops) {
    integer(integer_value(options.max_inputs), "maximum chain inputs", 1, 200);
    integer(integer_value(options.max_entry), "maximum entry inputs", 0, 199);
    integer(integer_value(options.max_programs), "maximum extension programs", 1, 200000);
    integer(integer_value(options.min_climb_inputs), "minimum climb inputs", 0, 200);
    LadderExtensions out;
    const std::int64_t cut = prefix.profile.duration;
    const std::vector<LadderEpisode>& prefix_episodes = prefix.episodes;
    const bool used = std::any_of(prefix_episodes.begin(), prefix_episodes.end(),
                                  [&](const LadderEpisode& e) { return e.column.id == column.id; });
    if (cut + 2 >= options.max_inputs || used) return out;
    const LadderEpisode& previous = prefix_episodes.at(prefix_episodes.size() - 1);
    const auto span = [&](std::int64_t lo, const std::optional<std::int64_t>& hi) {
        return (static_cast<double>(lo) + static_cast<double>(hi.value_or(lo + 1))) / 2;
    };
    const LadderFace preferred =
        exit_faces(previous.column, {flt(span(column.x, column.max_x)), flt(span(column.z, column.max_z))}).at(0);
    std::vector<LadderFace> faces = entry_channels(column, wall);
    std::stable_sort(faces.begin(), faces.end(), [&](const LadderFace& a, const LadderFace& b) {
        const auto key = [&](const LadderFace& f) {
            return std::pair<bool, bool>{f.axis != preferred.axis, f.direction == preferred.direction};
        };
        return key(a) < key(b);
    });
    out.entry_horizon = std::min(options.max_entry, options.max_inputs - cut - 2);
    out.entry_horizon_clipped = options.max_entry > out.entry_horizon;
    out.max_programs = options.max_programs;
    std::vector<LadderEntry> entries;
    std::map<std::string, LadderFace> channels;
    for (const LadderFace& face : faces)
        for (std::int64_t state = 0; state <= out.entry_horizon; ++state) {
            const std::string channel = face.channel.value() + "@" + std::to_string(state);
            channels.insert_or_assign(channel, face);
            entries.push_back({face.family.value(), channel, std::nullopt, state, {}, std::nullopt, std::nullopt});
        }
    out.entry_window_drops = std::max<std::int64_t>(0, static_cast<std::int64_t>(entries.size()) - 64);
    if (entries.size() > 64) entries.resize(64);
    if (entries.empty()) {
        out.unprobed_entries = true;
        return out;
    }
    const Trace& trace = prefix.trace;
    const ScalarState start{false, trace.position.at(trace.position.size() - 1), trace.hit.at(trace.hit.size() - 1),
                            trace.velocity.at(trace.velocity.size() - 1)};
    LadderRequest request;
    request.initial = start;
    request.min_y = column.min_y;
    request.max_y = column.max_y;
    request.entries = entries;
    request.allow_primary_climb = wall.mode != ClimbWallMode::fall_only;
    request.finish_at_exit = true;
    request.jump_at_start = false;
    request.max_inputs = options.max_inputs - cut;
    request.entry_delay = 0;
    request.max_skeletons = 16000;
    request.max_schedules = std::min<std::int64_t>(200000, options.max_programs * 32);
    request.max_mask_work = 200000;
    const LadderRequest prepared = checked_ladder_request(std::move(request));
    for (const LadderEntry& entry : prepared.entries) {
        out.unprobed_entries = out.unprobed_entries || entry.first_candidate_state.has_value();
        out.entry_windows.push_back(entry);
    }
    LadderSchedules generated = generate_ladder_schedules(prepared, {stops.deadline_passed, stops.cancelled});
    MixedSchedulePool mixed =
        mixed_schedule_pool(prepared, options.solids, generated.schedules, options.max_contact_variants,
                            options.max_events, {stops.deadline_passed, stops.cancelled, {}});
    std::vector<LadderSchedule> schedules = std::move(generated.schedules);
    for (LadderSchedule& m : mixed.schedules) schedules.push_back(std::move(m));
    mixed.schedules.clear();
    out.generated = static_cast<std::int64_t>(schedules.size());
    out.generation = std::move(generated.run);
    out.mixed_contacts = std::move(mixed);
    const std::string& first_channel = faces.at(0).channel.value();
    std::vector<std::pair<std::tuple<bool, std::int64_t, std::int64_t>, const LadderSchedule*>> ranked;
    for (const LadderSchedule& s : schedules) {
        const std::int64_t hit_count = true_count(s.hit);
        if (hit_count < options.min_climb_inputs) continue;
        const std::string& channel = s.entry_channel;
        ranked.push_back({{channel.substr(0, channel.find('@')) != first_channel, true_count(s.sneak),
                           s.exit_kind == LadderExitKind::top ? s.ticks : -hit_count},
                          &s});
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    struct Group {
        std::int64_t entry_state;
        LadderExitKind exit_kind;
        bool any_hit;
        Value signature;
        std::vector<const LadderSchedule*> members;
        bool same(const Group& o) const {
            return entry_state == o.entry_state && exit_kind == o.exit_kind && any_hit == o.any_hit &&
                   json_equal(signature, o.signature);
        }
    };
    std::vector<Group> groups;
    for (const auto& [rank, s] : ranked) {
        Group key{s->entry_state, s->exit_kind, true_count(s->hit) > 0, signature_value(s->contact_events), {s}};
        auto found = std::find_if(groups.begin(), groups.end(), [&](const Group& g) { return g.same(key); });
        if (found == groups.end()) {
            groups.push_back(std::move(key));
        } else {
            found->members.push_back(s);
        }
    }
    std::vector<const Group*> by_rank, by_key;
    for (const Group& g : groups) {
        by_rank.push_back(&g);
        by_key.push_back(&g);
    }
    std::stable_sort(by_rank.begin(), by_rank.end(), [](const Group* a, const Group* b) {
        return std::tuple{a->entry_state, a->exit_kind != LadderExitKind::top, !a->any_hit} <
               std::tuple{b->entry_state, b->exit_kind != LadderExitKind::top, !b->any_hit};
    });
    std::stable_sort(by_key.begin(), by_key.end(), [](const Group* a, const Group* b) {
        if (std::tie(a->entry_state, a->exit_kind, a->any_hit) != std::tie(b->entry_state, b->exit_kind, b->any_hit))
            return std::tie(a->entry_state, a->exit_kind, a->any_hit) <
                   std::tie(b->entry_state, b->exit_kind, b->any_hit);
        return json_compare(a->signature, b->signature) < 0;
    });
    std::vector<const LadderSchedule*> ordered;
    for (const Group* g : by_rank) ordered.push_back(g->members.at(0));
    for (const Group* g : by_key) ordered.insert(ordered.end(), g->members.begin() + 1, g->members.end());
    ordered = interleave_families<const LadderSchedule*>(
        ordered,
        [](const LadderSchedule* const& s) { return canonical_json(signature_value(s->contact_events)); },
        [](const LadderSchedule* const& s) { return std::to_string(s->entry_state); });
    const LadderFace exit_face = exit_faces(column, options.toward).at(0);
    for (const LadderSchedule* s : ordered) {
        if (static_cast<std::int64_t>(out.programs.size()) >= options.max_programs || stopped(stops)) break;
        std::vector<LadderEpisode> episodes = prefix_episodes;
        episodes.back().exit_face = preferred;
        episodes.push_back(
            episode_from_event({std::nullopt, *s, column, wall, channels.at(s->entry_channel), exit_face}, cut));
        std::vector<ContactEvent> contacts = prefix.profile.contact_events;
        for (ContactEvent e : s->contact_events) {
            e.offset += cut;
            contacts.push_back(std::move(e));
        }
        std::vector<bool> sneak = prefix.profile.sneak;
        sneak.insert(sneak.end(), s->sneak.begin(), s->sneak.end());
        if (std::optional<LadderComposition> program =
                recompose(prefix, episodes, std::nullopt, options.max_inputs, sneak, contacts))
            out.programs.push_back(std::move(*program));
    }
    return out;
}

FinishedPrograms finish_programs(const LadderComposition& prefix, const Num& target_top, const std::vector<Box>& solids,
                                 std::int64_t max_inputs, std::int64_t max_contact_variants, std::int64_t max_events,
                                 const ContactStops& stops) {
    FinishedPrograms out;
    const std::optional<LadderComposition> finish =
        recompose(prefix, prefix.episodes, target_top, max_inputs, std::nullopt, std::nullopt);
    if (finish) out.programs.push_back(*finish);
    const std::int64_t cut = prefix.profile.duration;
    if (cut >= max_inputs || !max_contact_variants) return out;
    const ContactSeed seed =
        finish ? ContactSeed{finish->profile.duration, finish->trace, finish->profile.ladder_ticks, {}}
               : program_seed(prefix, max_inputs);
    if (cut >= seed.ticks) return out;
    out.final_air = contact_variants(solids, seed.ticks, {seed}, cut, std::nullopt, prefix.profile.contact_events,
                                     std::min<std::int64_t>(256, max_contact_variants), max_events,
                                     {stops.deadline_passed, stops.cancelled, {}});
    for (const std::vector<ContactEvent>& contacts : out.final_air->variants) {
        if (stopped(stops)) return out;
        if (std::optional<LadderComposition> changed =
                recompose(prefix, prefix.episodes, target_top, max_inputs, std::nullopt, contacts))
            out.programs.push_back(std::move(*changed));
    }
    return out;
}

ChainPrograms iter_chain_programs(const LadderEvent& first, const std::vector<LadderRegion>& regions,
                                  const std::vector<Box>& solids, const Support& target, const ChainOptions& options,
                                  const ContactStops& stops) {
    integer(integer_value(options.max_interactions), "maximum ladder interactions", 1, 200);
    integer(integer_value(options.max_prefixes), "maximum chain prefixes", 1, 200000);
    integer(integer_value(options.max_pending), "maximum pending chain prefixes", 1, 200000);
    ChainPrograms out;
    ChainReport& report = out.report;
    report.max_interactions = options.max_interactions;
    report.max_pending = options.max_pending;
    std::optional<LadderComposition> initial = open_program(first);
    if (!initial) {
        report.termination = ChainTermination::invalid_initial_prefix;
        return out;
    }
    struct Entry {
        std::int64_t duration, serial;
        LadderComposition program;
    };
    const auto later = [](const Entry& a, const Entry& b) {
        return std::tie(a.duration, a.serial) > std::tie(b.duration, b.serial);
    };
    std::vector<Entry> pending;
    pending.push_back({initial->profile.duration, 0, std::move(*initial)});
    std::int64_t serial = 0;
    const std::array<Num, 2> point{flt((target.bounds[0].value + target.bounds[1].value) / 2),
                                   flt((target.bounds[2].value + target.bounds[3].value) / 2)};
    report.termination = ChainTermination::exhausted;
    while (!pending.empty()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            report.termination = ChainTermination::deadline;
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            report.termination = ChainTermination::cancelled;
            break;
        }
        if (report.expanded_prefixes >= options.max_prefixes) {
            report.termination = ChainTermination::prefix_limit;
            break;
        }
        std::pop_heap(pending.begin(), pending.end(), later);
        const LadderComposition prefix = std::move(pending.back().program);
        pending.pop_back();
        ++report.expanded_prefixes;
        const std::vector<LadderEpisode>& episodes = prefix.episodes;
        if (episodes.size() > 1) {
            FinishedPrograms finished = finish_programs(prefix, target.top, solids, options.max_inputs,
                                                        options.max_contact_variants, options.max_events, stops);
            for (LadderComposition& p : finished.programs) out.programs.push_back(std::move(p));
            finished.programs.clear();
            report.generation.emplace_back(std::move(finished));
        }
        if (static_cast<std::int64_t>(episodes.size()) >= options.max_interactions) continue;
        for (const LadderRegion& region : regions) {
            if (std::any_of(episodes.begin(), episodes.end(),
                            [&](const LadderEpisode& e) { return e.column.id == region.id; }))
                continue;
            for (const ClimbWall& wall : movement_contexts(region, solids, options.min_climb_inputs == 0)) {
                AppendOptions append;
                append.toward = point;
                append.max_inputs = options.max_inputs;
                append.max_entry = options.max_entry;
                append.max_programs = options.max_programs;
                append.solids = solids;
                append.max_contact_variants = options.max_contact_variants;
                append.max_events = options.max_events;
                append.min_climb_inputs = options.min_climb_inputs;
                LadderExtensions extension = options.append_programs
                                                 ? options.append_programs(prefix, region, wall, append, stops)
                                                 : append_ladder_programs(prefix, region, wall, append, stops);
                report.generated += extension.generated;
                for (LadderComposition& program : extension.programs) {
                    ++serial;
                    pending.push_back({program.profile.duration, serial, std::move(program)});
                    std::push_heap(pending.begin(), pending.end(), later);
                }
                extension.programs.clear();
                report.generation.emplace_back(std::move(extension));
                if (static_cast<std::int64_t>(pending.size()) > options.max_pending) {
                    report.queue_drops += static_cast<std::int64_t>(pending.size()) - options.max_pending;
                    std::sort(pending.begin(), pending.end(),
                              [&](const Entry& a, const Entry& b) { return later(b, a); });
                    pending.resize(static_cast<std::size_t>(options.max_pending));
                    std::make_heap(pending.begin(), pending.end(), later);
                }
            }
        }
    }
    report.remaining_prefixes = static_cast<std::int64_t>(pending.size());
    return out;
}

}  // namespace pkc
