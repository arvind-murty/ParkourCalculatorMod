#include "pkc/movement/ladder/transfers.hpp"

#include <algorithm>
#include <map>
#include <queue>
#include <set>
#include <tuple>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../contact_records.hpp"
#include "schedule_records.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

bool is_text(const Value& value, const char* expected) {
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
}

Array padded(const Array& values, std::size_t size) {  // `values` padded with false or cut to `size`
    Array out(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(size, values.size())));
    out.resize(size, boolean(false));
    return out;
}

std::int64_t truthy_count(const Array& values) {
    return std::count_if(values.begin(), values.end(), [](const Value& v) { return is_truthy(v); });
}

const Value& last(const Array& values) { return values.at(values.size() - 1); }

// The contact signature of `events` as JSON: per-event lists, sorted.
Value signature_value(const Array& events) {
    Array parts;
    for (const Value& e : events) {
        const Object& event = fields(e);
        const Value* role = get(event, "role");
        const Value* step = get(event, "step");
        parts.push_back(array({at(event, "offset"), at(event, "axis"), at(event, "direction"), at(event, "plane"),
                               at(event, "boxes"), get_or_null(event, "surface"), at(event, "regions"),
                               role ? *role : text("contact"), step ? *step : boolean(false)}));
    }
    std::stable_sort(parts.begin(), parts.end(), [](const Value& a, const Value& b) { return json_compare(a, b) < 0; });
    return array(parts);
}

Array events_of(const Object& schedule) {
    const Value* events = get(schedule, "contactEvents");
    return events ? items(*events) : Array{};
}

Value without(const Object& object_fields, std::initializer_list<const char*> keys) {
    Object out;
    for (const auto& field : object_fields)
        if (std::none_of(keys.begin(), keys.end(), [&](const char* k) { return field.first == k; }))
            out.emplace_back(field.first, field.second);
    return object(std::move(out));
}

void stop_flags(const ContactStops& stops, bool& deadline, bool& cancelled) {
    deadline = stops.deadline_passed && stops.deadline_passed();
    cancelled = stops.cancelled && stops.cancelled();
}

}  // namespace

Value episode_from_event(const Value& event_value, std::int64_t offset) {
    const Object& event = fields(event_value);
    const Object& s = fields(at(event, "schedule"));
    Array hits;
    const Array& hit = items(at(s, "hit"));
    for (std::size_t t = 0; t < hit.size(); ++t)
        if (is_truthy(hit[t])) hits.push_back(integer_value(offset + static_cast<std::int64_t>(t)));
    Object episode{{"column", at(event, "column")},
                   {"wall", at(event, "wall")},
                   {"entryState", integer_value(offset + as_int(at(s, "entryState")))},
                   {"exitState", integer_value(offset + as_int(at(s, "exitState")))},
                   {"hitInputs", array(hits)},
                   {"entryFace", at(event, "entryFace")},
                   {"exitFace", at(event, "exitFace")},
                   {"exitKind", at(s, "exitKind")}};
    if (const Value* window = get(s, "climbWindow"); window && !is_null(*window)) {
        Array shifted;
        for (const Value& t : items(*window)) shifted.push_back(integer_value(offset + as_int(t)));
        put(episode, "climbWindow", array(shifted));
    }
    const Value* generated = get(s, "generatedUnits");
    const Value* movement = get(s, "movementUnits");
    if ((generated && !is_null(*generated)) || (movement && !is_null(*movement))) {
        const Value& units = generated ? *generated : *movement;  // generatedUnits, else movementUnits
        const Value& region = at(fields(at(event, "column")), "id");
        Array ladder_units_out;
        for (const Value& u : items(units))
            if (as_text(at(fields(u), "type")).rfind("ladder_", 0) == 0)
                ladder_units_out.push_back(object(with(
                    fields(codec::encode(shifted_unit(codec::from_value<MovementUnit>(u, "unit"), offset))), "region",
                    region)));
        put(episode, "generatedUnits", array(ladder_units_out));
    }
    return object(std::move(episode));
}

Value open_program(const Value& event_value) {
    const Object& s = fields(at(fields(event_value), "schedule"));
    const Object& trace = fields(at(s, "trace"));
    const std::int64_t exit_state = as_int(at(s, "exitState"));
    EpisodeOptions options;
    options.max_inputs = as_int(at(s, "ticks"));
    const Array& sneak = items(at(s, "sneak"));
    options.sneak = array(Array(sneak.begin(), sneak.begin() + std::min<std::ptrdiff_t>(exit_state, static_cast<std::ptrdiff_t>(sneak.size()))));
    for (const Value& e : events_of(s))
        if (as_int(at(fields(e), "offset")) < exit_state) options.contacts.push_back(e);
    options.initial_velocity = items(at(trace, "velocity"))[0];
    options.initial_ground = is_truthy(items(at(trace, "onGround"))[0]);
    options.jump_at_start = !is_null(items(at(fields(at(trace, "vertical")), "jumpVelocity"))[0]);
    return compose_ladder_episodes(items(at(trace, "position"))[0], kNull, array({episode_from_event(event_value)}), options);
}

Value recompose(const Value& prefix_value, const Value& episodes, const Value& target_top, std::int64_t max_inputs,
                const Value& sneak, const Value& contacts) {
    const Object& prefix = fields(prefix_value);
    const Object& trace = fields(at(prefix, "trace"));
    const Object& profile = fields(at(prefix, "profile"));
    EpisodeOptions options;
    options.max_inputs = max_inputs;
    options.sneak = is_null(sneak) ? at(profile, "sneak") : sneak;
    options.contacts = items(is_null(contacts) ? at(profile, "contactEvents") : contacts);
    options.initial_velocity = items(at(trace, "velocity"))[0];
    options.initial_ground = is_truthy(items(at(trace, "onGround"))[0]);
    options.jump_at_start = !is_null(items(at(fields(at(trace, "vertical")), "jumpVelocity"))[0]);
    return compose_ladder_episodes(items(at(trace, "position"))[0], target_top, episodes, options);
}

Value program_seed(const Value& program_value, std::int64_t horizon) {
    const Object& program = fields(program_value);
    const Object& profile = fields(at(program, "profile"));
    const Object& initial = fields(at(program, "trace"));
    const Array ladder = padded(items(at(profile, "ladderTicks")), static_cast<std::size_t>(horizon + 1));
    const Array sneak = padded(items(at(profile, "sneak")), static_cast<std::size_t>(horizon));
    const Array hits = padded(items(at(initial, "hit")), static_cast<std::size_t>(horizon));
    Array jump;
    for (const Value& yes : padded(items(at(profile, "jump")), static_cast<std::size_t>(horizon)))
        jump.push_back(is_truthy(yes) ? real(f32(.42)) : kNull);
    const Value start = object({{"position", items(at(initial, "position"))[0]},
                                {"velocity", items(at(initial, "velocity"))[0]},
                                {"onGround", items(at(initial, "onGround"))[0]},
                                {"previousHorizontalCollision",
                                 at(fields(at(initial, "vertical")), "previousHorizontalCollision")}});
    TraceOptions landing;
    landing.stop_on_landing = true;
    const Value trace = codec::encode(trace_ladder_schedule(
        initial_y_state(start), flag_list(array(ladder), "ladder"), flag_list(array(sneak), "Sneak"),
        flag_list(array(hits), "hit"), impulse_list(array(jump), jump.size()),
        vertical_contacts_from_value(at(profile, "contacts")), flt(.005), landing));
    const std::int64_t ticks = as_int(at(fields(trace), "ticks"));
    return object({{"ticks", integer_value(ticks)},
                   {"trace", trace},
                   {"ladderTicks", array(Array(ladder.begin(), ladder.begin() + std::min<std::ptrdiff_t>(ticks + 1, static_cast<std::ptrdiff_t>(ladder.size()))))}});
}

Value append_ladder_programs(const Value& prefix_value, const Value& column_value, const Value& wall_value,
                             const AppendOptions& options, const ContactStops& stops) {
    integer(integer_value(options.max_inputs), "maximum chain inputs", 1, 200);
    integer(integer_value(options.max_entry), "maximum entry inputs", 0, 199);
    integer(integer_value(options.max_programs), "maximum extension programs", 1, 200000);
    integer(integer_value(options.min_climb_inputs), "minimum climb inputs", 0, 200);
    const Object& prefix = fields(prefix_value);
    const Object& column = fields(column_value);
    const Object& wall = fields(wall_value);
    const LadderRegion region = codec::from_value<LadderRegion>(column_value, "column");
    const std::int64_t cut = as_int(at(fields(at(prefix, "profile")), "duration"));
    const Array& prefix_episodes = items(at(prefix, "episodes"));
    const bool used = std::any_of(prefix_episodes.begin(), prefix_episodes.end(), [&](const Value& e) {
        return json_equal(at(fields(at(fields(e), "column")), "id"), at(column, "id"));
    });
    if (cut + 2 >= options.max_inputs || used) return object({{"programs", array({})}, {"generated", integer_value(0)}});
    const Object& previous = fields(last(prefix_episodes));
    const auto span = [&](const char* low, const char* high) {
        const Value* upper = get(column, high);
        const double lo = num(at(column, low)).value;
        return (lo + (upper ? num(*upper).value : lo + 1)) / 2;
    };
    const Value preferred = codec::encode(exit_faces(codec::from_value<LadderRegion>(at(previous, "column"), "column"),
                                                     {flt(span("x", "maxX")), flt(span("z", "maxZ"))})
                                              .at(0));
    const Object& preferred_face = fields(preferred);
    const Value channels_value =
        codec::encode(entry_channels(region, codec::from_value<ClimbWall>(wall_value, "wall")));
    Array faces = items(channels_value);
    std::stable_sort(faces.begin(), faces.end(), [&](const Value& a, const Value& b) {
        const auto key = [&](const Value& f) {
            const Object& face = fields(f);
            return std::pair<bool, bool>{!json_equal(at(face, "axis"), at(preferred_face, "axis")),
                                         json_equal(at(face, "direction"), at(preferred_face, "direction"))};
        };
        return key(a) < key(b);
    });
    const std::int64_t horizon = std::min(options.max_entry, options.max_inputs - cut - 2);
    Array entries;
    std::map<std::string, Value> channels;
    for (const Value& face : faces)
        for (std::int64_t state = 0; state <= horizon; ++state) {
            const std::string channel = as_text(at(fields(face), "channel")) + "@" + std::to_string(state);
            channels.insert_or_assign(channel, face);
            entries.push_back(object({{"family", at(fields(face), "family")},
                                      {"channel", text(channel)},
                                      {"firstCandidateState", integer_value(state)}}));
        }
    const std::int64_t dropped = std::max<std::int64_t>(0, static_cast<std::int64_t>(entries.size()) - 64);
    if (entries.size() > 64) entries.resize(64);
    if (entries.empty())
        return object({{"programs", array({})}, {"generated", integer_value(0)}, {"entryProbes", array({})},
                       {"unprobedEntries", boolean(true)}});
    const Object& trace = fields(at(prefix, "trace"));
    const Value request = object(
        {{"version", integer_value(1)},
         {"initial", object({{"position", last(items(at(trace, "position")))},
                             {"velocity", last(items(at(trace, "velocity")))},
                             {"onGround", boolean(false)},
                             {"previousHorizontalCollision", last(items(at(trace, "hit")))}})},
         {"region", object({{"minY", at(column, "minY")}, {"maxY", at(column, "maxY")}})},
         {"entries", array(entries)},
         {"allowPrimaryClimb", boolean(!is_text(get_or_null(wall, "mode"), "fall_only"))},
         {"finishAtExit", boolean(true)},
         {"jumpAtStart", boolean(false)},
         {"maxInputs", integer_value(options.max_inputs - cut)},
         {"entryDelay", integer_value(0)},
         {"maxSkeletons", integer_value(16000)},
         {"maxSchedules", integer_value(std::min<std::int64_t>(200000, options.max_programs * 32))},
         {"maxMaskWork", integer_value(200000)}});
    const LadderRequest prepared = prepare_ladder_request(request);
    const LadderSchedules generated = generate_ladder_schedules(prepared, {stops.deadline_passed, stops.cancelled});
    const MixedSchedulePool mixed =
        mixed_schedule_pool(prepared, codec::from_value<std::vector<Box>>(array(options.solids), "solids"),
                            generated.schedules, options.max_contact_variants, options.max_events,
                            {stops.deadline_passed, stops.cancelled, {}});
    Array schedules = items(codec::encode(generated.schedules));
    for (const LadderSchedule& m : mixed.schedules) schedules.push_back(codec::encode(m));
    const std::string first_channel = as_text(at(fields(faces.at(0)), "channel"));
    std::vector<std::pair<std::tuple<bool, std::int64_t, std::int64_t>, Value>> ranked;
    for (const Value& s_value : schedules) {
        const Object& s = fields(s_value);
        const std::int64_t hit_count = truthy_count(items(at(s, "hit")));
        if (hit_count < options.min_climb_inputs) continue;
        const std::string& channel = as_text(at(s, "entryChannel"));
        ranked.push_back({{channel.substr(0, channel.find('@')) != first_channel, truthy_count(items(at(s, "sneak"))),
                           is_text(at(s, "exitKind"), "top") ? as_int(at(s, "ticks")) : -hit_count},
                          s_value});
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    struct Group {
        Value key;  // (entryState, exitKind, any hit, contact signature)
        Array members;
    };
    std::vector<Group> groups;
    for (const auto& [rank, s_value] : ranked) {
        const Object& s = fields(s_value);
        const Value key = array({at(s, "entryState"), at(s, "exitKind"), boolean(truthy_count(items(at(s, "hit"))) > 0),
                                 signature_value(events_of(s))});
        auto found = std::find_if(groups.begin(), groups.end(), [&](const Group& g) { return json_equal(g.key, key); });
        if (found == groups.end()) groups.push_back({key, Array{s_value}});
        else found->members.push_back(s_value);
    }
    std::vector<const Group*> by_rank, by_key;
    for (const Group& g : groups) {
        by_rank.push_back(&g);
        by_key.push_back(&g);
    }
    std::stable_sort(by_rank.begin(), by_rank.end(), [](const Group* a, const Group* b) {
        const Array &x = items(a->key), &y = items(b->key);
        const auto rank = [](const Array& k) {
            return std::tuple<std::int64_t, bool, bool>{as_int(k[0]), !is_text(k[1], "top"), !is_truthy(k[2])};
        };
        return rank(x) < rank(y);
    });
    std::stable_sort(by_key.begin(), by_key.end(), [](const Group* a, const Group* b) { return json_compare(a->key, b->key) < 0; });
    Array ordered;
    for (const Group* g : by_rank) ordered.push_back(g->members.at(0));
    for (const Group* g : by_key) ordered.insert(ordered.end(), g->members.begin() + 1, g->members.end());
    ordered = interleave_families<Value>(
        ordered, [](const Value& s) { return dumps(signature_value(events_of(fields(s))), false, true); },
        [](const Value& s) { return dumps(at(fields(s), "entryState"), false, true); });
    Array programs;
    const Object& prefix_profile = fields(at(prefix, "profile"));
    const Value exit_face =
        codec::encode(exit_faces(region, codec::from_value<std::array<Num, 2>>(options.toward, "toward")).at(0));
    for (const Value& s_value : ordered) {
        bool deadline = false, cancelled = false;
        if (static_cast<std::int64_t>(programs.size()) < options.max_programs) stop_flags(stops, deadline, cancelled);
        if (static_cast<std::int64_t>(programs.size()) >= options.max_programs || deadline || cancelled) break;
        const Object& s = fields(s_value);
        Array episodes = prefix_episodes;
        episodes.back() = object(with(fields(episodes.back()), "exitFace", preferred));
        const Value event = object({{"schedule", s_value},
                                    {"column", column_value},
                                    {"wall", wall_value},
                                    {"entryFace", channels.at(as_text(at(s, "entryChannel")))},
                                    {"exitFace", exit_face}});
        episodes.push_back(episode_from_event(event, cut));
        Array contacts = items(at(prefix_profile, "contactEvents"));
        for (const Value& e : events_of(s))
            contacts.push_back(object(with(fields(e), "offset", integer_value(cut + as_int(at(fields(e), "offset"))))));
        Array sneak = items(at(prefix_profile, "sneak"));
        for (const Value& v : items(at(s, "sneak"))) sneak.push_back(v);
        const Value program = recompose(prefix_value, array(episodes), kNull, options.max_inputs, array(sneak), array(contacts));
        if (!is_null(program)) programs.push_back(program);
    }
    return object({{"programs", array(programs)},
                   {"generated", integer_value(static_cast<std::int64_t>(schedules.size()))},
                   {"generation", codec::encode(generated.run)},
                   {"mixedContacts", without(fields(codec::encode(mixed)), {"schedules"})},
                   {"unprobedEntries", boolean(std::any_of(entries.begin(), entries.end(), [](const Value& e) {
                        return get(fields(e), "firstCandidateState") != nullptr;
                    }))},
                   {"entryProbeMode", text("unprobed")},
                   {"entryProbes", array({})},
                   {"entryWindows", array(entries)},
                   {"deferredEntryWindows", array({})},
                   {"entryWindowDrops", integer_value(dropped)},
                   {"entryHorizon", integer_value(horizon)},
                   {"entryHorizonClipped", boolean(options.max_entry > horizon)},
                   {"maxPrograms", integer_value(options.max_programs)}});
}

Value finish_programs(const Value& prefix_value, const Value& target_top, const Array& solids, std::int64_t max_inputs,
                      std::int64_t max_contact_variants, std::int64_t max_events, const ContactStops& stops) {
    const Object& prefix = fields(prefix_value);
    Array programs;
    Object report;
    const Value finish = recompose(prefix_value, at(prefix, "episodes"), target_top, max_inputs, kNull, kNull);
    if (!is_null(finish)) programs.push_back(finish);
    const auto result = [&] { return object({{"programs", array(programs)}, {"report", object(report)}}); };
    const std::int64_t cut = as_int(at(fields(at(prefix, "profile")), "duration"));
    if (cut >= max_inputs || !max_contact_variants) return result();
    Value seed;
    if (!is_null(finish)) {
        const Object& f = fields(finish);
        seed = object({{"ticks", at(fields(at(f, "profile")), "duration")},
                       {"trace", at(f, "trace")},
                       {"ladderTicks", at(fields(at(f, "profile")), "ladderTicks")}});
    } else {
        seed = program_seed(prefix_value, max_inputs);
    }
    const std::int64_t ticks = as_int(at(fields(seed), "ticks"));
    if (cut >= ticks) return result();
    const ContactSeed typed_seed{ticks, codec::from_value<Trace>(at(fields(seed), "trace"), "trace"),
                                 codec::from_value<std::vector<bool>>(at(fields(seed), "ladderTicks"), "ladderTicks"),
                                 {}};
    const Value variants = codec::encode(contact_variants(
        codec::from_value<std::vector<Box>>(array(solids), "solids"), ticks, {typed_seed}, cut, std::nullopt,
        contact_events_from_value(at(fields(at(prefix, "profile")), "contactEvents")),
        std::min<std::int64_t>(256, max_contact_variants), max_events, {stops.deadline_passed, stops.cancelled, {}}));
    put(report, "phase", text("final_air"));
    for (const auto& [key, value] : fields(variants))
        if (key != "variants") put(report, key, value);
    for (const Value& contacts : items(at(fields(variants), "variants"))) {
        bool deadline = false, cancelled = false;
        stop_flags(stops, deadline, cancelled);
        if (deadline || cancelled) return result();
        const Value changed = recompose(prefix_value, at(prefix, "episodes"), target_top, max_inputs, kNull, contacts);
        if (!is_null(changed)) programs.push_back(changed);
    }
    return result();
}

Value iter_chain_programs(const Value& first, const Array& regions, const Array& solids, const Value& target_value,
                          const ChainOptions& options, const ContactStops& stops) {
    integer(integer_value(options.max_interactions), "maximum ladder interactions", 1, 200);
    integer(integer_value(options.max_prefixes), "maximum chain prefixes", 1, 200000);
    integer(integer_value(options.max_pending), "maximum pending chain prefixes", 1, 200000);
    Object report;
    Array programs;
    const auto result = [&] { return object({{"programs", array(programs)}, {"report", object(report)}}); };
    const Value initial = open_program(first);
    if (is_null(initial)) {
        put(report, "generated", integer_value(0));
        put(report, "termination", text("invalid_initial_prefix"));
        return result();
    }
    using Entry = std::tuple<std::int64_t, std::int64_t, Value>;  // (duration, serial, program)
    const auto later = [](const Entry& a, const Entry& b) {
        return std::tie(std::get<0>(a), std::get<1>(a)) > std::tie(std::get<0>(b), std::get<1>(b));
    };
    std::vector<Entry> pending{{as_int(at(fields(at(fields(initial), "profile")), "duration")), 0, initial}};
    std::int64_t serial = 0, expanded = 0, generated = 0, drops = 0;
    Array records;  // final reports are filled in place: entries are indices into `finals`
    const Object& target = fields(target_value);
    const Array& bounds = items(at(target, "bounds"));
    const Value point = array({real((num(bounds[0]).value + num(bounds[1]).value) / 2),
                               real((num(bounds[2]).value + num(bounds[3]).value) / 2)});
    std::string termination = "exhausted";
    while (!pending.empty()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            termination = "deadline";
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            termination = "cancelled";
            break;
        }
        if (expanded >= options.max_prefixes) {
            termination = "prefix_limit";
            break;
        }
        std::pop_heap(pending.begin(), pending.end(), later);
        const Value prefix = std::get<2>(pending.back());
        pending.pop_back();
        ++expanded;
        put(report, "generated", integer_value(generated));
        put(report, "expandedPrefixes", integer_value(expanded));
        put(report, "remainingPrefixes", integer_value(static_cast<std::int64_t>(pending.size())));
        put(report, "termination", text("in_progress"));
        put(report, "queueDrops", integer_value(drops));
        put(report, "generation", array(records));
        put(report, "unprobedEntries", boolean(true));
        put(report, "maxInteractions", integer_value(options.max_interactions));
        put(report, "minimumTicksProven", boolean(false));
        const Array& episodes = items(at(fields(prefix), "episodes"));
        if (episodes.size() > 1) {
            const Value finished = finish_programs(prefix, at(target, "top"), solids, options.max_inputs,
                                                   options.max_contact_variants, options.max_events, stops);
            records.push_back(at(fields(finished), "report"));
            for (const Value& p : items(at(fields(finished), "programs"))) programs.push_back(p);
        }
        if (static_cast<std::int64_t>(episodes.size()) >= options.max_interactions) continue;
        for (const Value& region : regions) {
            const Value& id = at(fields(region), "id");
            if (std::any_of(episodes.begin(), episodes.end(),
                            [&](const Value& e) { return json_equal(at(fields(at(fields(e), "column")), "id"), id); }))
                continue;
            const std::vector<Box> boxes = codec::from_value<std::vector<Box>>(array(solids), "solids");
            const Value walls = codec::encode(movement_contexts(codec::from_value<LadderRegion>(region, "region"),
                                                                boxes, options.min_climb_inputs == 0));
            for (const Value& wall : items(walls)) {
                AppendOptions append;
                append.toward = point;
                append.max_inputs = options.max_inputs;
                append.max_entry = options.max_entry;
                append.max_programs = options.max_programs;
                append.solids = solids;
                append.max_contact_variants = options.max_contact_variants;
                append.max_events = options.max_events;
                append.min_climb_inputs = options.min_climb_inputs;
                const Value extension = options.append_programs ? options.append_programs(prefix, region, wall, append, stops)
                                                                : append_ladder_programs(prefix, region, wall, append, stops);
                const Object& ext = fields(extension);
                generated += as_int(at(ext, "generated"));
                records.push_back(without(ext, {"programs"}));
                for (const Value& program : items(at(ext, "programs"))) {
                    ++serial;
                    pending.emplace_back(as_int(at(fields(at(fields(program), "profile")), "duration")), serial, program);
                    std::push_heap(pending.begin(), pending.end(), later);
                }
                if (static_cast<std::int64_t>(pending.size()) > options.max_pending) {
                    drops += static_cast<std::int64_t>(pending.size()) - options.max_pending;
                    std::sort(pending.begin(), pending.end(), [&](const Entry& a, const Entry& b) { return later(b, a); });
                    pending.resize(static_cast<std::size_t>(options.max_pending));
                    std::make_heap(pending.begin(), pending.end(), later);
                }
            }
        }
    }
    const bool unprobed = true;  // no entry probe: every record's windows are unprobed
    put(report, "generated", integer_value(generated));
    put(report, "expandedPrefixes", integer_value(expanded));
    put(report, "remainingPrefixes", integer_value(static_cast<std::int64_t>(pending.size())));
    put(report, "termination", text(termination));
    put(report, "generation", array(records));
    put(report, "unprobedEntries", boolean(unprobed));
    put(report, "maxInteractions", integer_value(options.max_interactions));
    put(report, "minimumTicksProven", boolean(false));
    put(report, "queueDrops", integer_value(drops));
    put(report, "maxPending", integer_value(options.max_pending));
    return result();
}

}  // namespace pkc
