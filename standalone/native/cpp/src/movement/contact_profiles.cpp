#include "pkc/movement/contact_profiles.hpp"

#include <algorithm>
#include <map>
#include <set>

#include "../schema.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

int axis_index(Axis axis) { return axis == Axis::x ? 0 : axis == Axis::y ? 1 : 2; }

std::vector<std::int64_t> all_members(const std::vector<Box>& solids) {
    std::vector<std::int64_t> members;
    for (std::size_t i = 0; i < solids.size(); ++i) members.push_back(static_cast<std::int64_t>(i));
    return members;
}

std::string solid_names(const FaceOption& option, const std::optional<std::vector<std::string>>& block_ids) {
    std::set<std::string> names;
    for (const std::int64_t i : option.members)
        names.insert(block_ids && !block_ids->empty() ? block_ids->at(static_cast<std::size_t>(i))
                                                      : "solid:" + std::to_string(i));
    std::string joined;
    for (const std::string& name : names) joined += (joined.empty() ? "" : "+") + name;
    return joined;
}

// A canonical text of a tuple key, numbers compared by value (1 == 1.0).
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

std::string key_of(const Array& parts) {
    std::string out;
    key_text(out, array(parts));
    return out;
}

}  // namespace

std::vector<FaceOption> solid_contact_options(const std::vector<Box>& solids, int axis, std::int64_t sign,
                                              const Num& clearance, const std::vector<std::int64_t>& members) {
    const SceneGeometry geometry(solids);
    std::vector<FaceOption> out;
    for (const ContactOption& option : geometry.contact_options(axis, sign, clearance, members))
        out.push_back(face_option(option, solids));
    return out;
}

std::pair<double, double> wall_heights(const Region& region, Axis axis) {
    return axis == Axis::x ? std::pair{region[0].value, region[2].value} : std::pair{region[1].value, region[3].value};
}

std::vector<FaceOption> ceiling_options(const std::vector<Box>& solids) {
    return solid_contact_options(solids, 1, -1, flt(kSolverMargin), all_members(solids));
}

std::vector<ContactEvent> ceiling_opportunities(const std::vector<Box>& solids, std::int64_t horizon) {
    const std::vector<FaceOption> options = ceiling_options(solids);
    std::vector<ContactEvent> out;
    for (std::int64_t tick = 0; tick < horizon; ++tick)
        for (const FaceOption& option : options)
            out.push_back(contact_event(option, Axis::y, 1, tick, ContactRole::ceiling,
                                        solid_names(option, std::nullopt)));
    return out;
}

std::vector<ContactEvent> ceiling_sequence(std::int64_t ticks, const Trace& trace, const std::vector<bool>& ladder,
                                           const FaceOption& option, std::int64_t start) {
    const VerticalTrace& config = trace.vertical;
    std::vector<VerticalContact> contacts;
    for (const VerticalContact& c : config.contacts)
        if (c.direction > 0 || c.step.value_or(false) || c.movement_case)
            contacts.push_back(c);
    std::vector<std::optional<Num>> jumps;
    for (const Nullable<Num>& j : config.jump_velocity) jumps.push_back(j.value);
    Num y = trace.position.at(0), vy = trace.velocity.at(0);
    bool ground = trace.on_ground.at(0);
    const double plane = option.plane.value;
    std::vector<ContactEvent> selected;
    for (std::int64_t tick = 0; tick < ticks; ++tick) {
        const auto t = static_cast<std::size_t>(tick);
        const bool on_ladder = ladder.at(t);
        const double move = vertical_move(config, tick, vy, on_ladder).value;
        if (tick >= start && move > 0 && y.value <= plane && plane < y.value + move) {
            const auto existing = std::find_if(contacts.begin(), contacts.end(),
                                               [&](const VerticalContact& c) { return c.state == tick + 1; });
            if (existing != contacts.end() && (existing->plane.value != plane || existing->direction != 1)) return {};
            if (existing == contacts.end()) contacts.push_back({tick + 1, 1, option.plane});
            selected.push_back(contact_event(option, Axis::y, 1, tick, ContactRole::ceiling));
        }
        const StepResult step = vertical_step(vertical_rows(contacts), jumps, config.sneak, config.threshold, tick, y,
                                              vy, on_ladder, ground, 0);
        if (step.failed) return {};
        y = step.proposed;
        ground = step.ground;
        vy = vertical_carry(step.carry, ladder.at(t + 1), trace.hit.at(t));
    }
    return selected;
}

std::optional<Profile> contact_profile(const Num& source_top, const std::optional<Num>& target_top,
                                       const std::vector<ContactEvent>& events, const ContactProfileOptions& options) {
    const std::int64_t n = options.max_inputs;
    const auto size = static_cast<std::size_t>(n);
    std::vector<bool> ladder = options.ladder.value_or(std::vector<bool>{});
    std::vector<bool> sneak = options.sneak.value_or(std::vector<bool>{});
    if (ladder.size() < size + 1) ladder.resize(size + 1, false);
    if (sneak.size() < size) sneak.resize(size, false);
    ladder.resize(size + 1);
    sneak.resize(size);
    std::vector<bool> hit(size, false);
    std::vector<VerticalContact> vertical;
    for (const ContactEvent& event : events) {
        const std::int64_t tick = event.offset;
        if (tick < 0 || tick >= n) return std::nullopt;
        if (event.axis == Axis::y) {
            VerticalContact row;
            row.state = tick + 1;
            if (!event.plane) fail("A vertical contact event needs its plane");
            row.plane = *event.plane;
            row.direction = event.direction;
            if (event.role == ContactRole::step) row.step = true;
            vertical.push_back(std::move(row));
        } else {
            hit[static_cast<std::size_t>(tick)] = true;
        }
    }
    std::vector<Nullable<Num>> jump(size);
    if (options.jump_at_start && !jump.empty()) jump[0].value = flt(f32(.42));
    const Num velocity = options.initial_velocity.value_or(flt(-kGravity * kYDrag));
    Trace trace;
    try {
        TraceOptions trace_options;
        trace_options.target_top = target_top;
        trace_options.min_landing_state = options.min_landing_state;
        trace_options.stop_on_landing = true;
        trace = trace_ladder_schedule(ScalarState{options.initial_ground, source_top, false, velocity}, ladder, sneak,
                                      hit, jump, vertical, flt(.005), trace_options);
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    if (trace.status != (target_top ? TraceStatus::landed : TraceStatus::simulated)) return std::nullopt;
    for (const ContactEvent& e : events)
        if (e.offset >= trace.ticks) return std::nullopt;
    std::vector<ContactEvent> checked;
    for (ContactEvent event : events) {
        if (event.axis != Axis::y) {
            const double y = trace.position.at(static_cast<std::size_t>(event.offset + 1)).value;
            std::vector<Region> regions;
            if (!event.regions) fail("A horizontal contact event needs its regions");
            for (const Region& r : *event.regions) {
                const auto [lo, hi] = wall_heights(r, event.axis);
                if (lo < y && y < hi) regions.push_back(r);
            }
            if (regions.empty()) return std::nullopt;
            event.regions = std::move(regions);
        }
        checked.push_back(std::move(event));
    }
    Profile profile;
    profile.duration = trace.ticks;
    profile.landing_phase = LandingPhase::pre;
    profile.position = trace.position;
    profile.velocity = trace.velocity;
    profile.grounded = trace.on_ground;
    profile.contacts = trace.vertical.contacts;
    for (const Nullable<Num>& v : trace.vertical.jump_velocity) profile.jump.push_back(v.value.has_value());
    profile.sneak = trace.sneak;
    profile.ladder_ticks = trace.ladder_ticks;
    profile.contact_events = std::move(checked);
    return profile;
}

std::vector<ContactEvent> contact_opportunities(const std::vector<Box>& solids, std::int64_t horizon,
                                                const std::optional<std::vector<std::string>>& block_ids,
                                                bool ceilings, bool horizontal) {
    struct Face {
        Axis axis;
        std::int64_t direction;
        FaceOption option;
    };
    std::vector<Face> faces;
    for (const std::int64_t direction : {1, -1})
        for (Axis axis : {Axis::x, Axis::z, Axis::y}) {
            const bool y = axis == Axis::y;
            if (!((!y && horizontal) || (y && ceilings && direction > 0))) continue;
            for (FaceOption& option : solid_contact_options(solids, axis_index(axis), -direction, flt(kSolverMargin),
                                                            all_members(solids)))
                faces.push_back({axis, direction, std::move(option)});
        }
    std::vector<ContactEvent> out;
    for (std::int64_t tick = 0; tick < horizon; ++tick)
        for (const Face& face : faces)
            out.push_back(contact_event(face.option, face.axis, face.direction, tick,
                                        face.axis == Axis::y ? ContactRole::ceiling : ContactRole::contact,
                                        solid_names(face.option, block_ids)));
    return out;
}

struct ContactCombinations::State {
    std::vector<ContactEvent> pool;
    std::int64_t max_events = 3, limit = 1000, inspected = 0;
    std::vector<LadderWindow> ladder_windows;
    std::function<bool()> cancelled;
    bool independent = false, finished = false;
    struct Stream {
        std::size_t size;
        std::vector<std::size_t> chosen;
        bool started = false, done = false;
        bool next(std::size_t n) {  // the next `size`-combination of 0..n-1, in lexicographic order
            if (!started) {
                started = true;
                if (size > n) return !(done = true);
                for (std::size_t i = 0; i < size; ++i) chosen.push_back(i);
                return true;
            }
            std::size_t i = size;
            while (i > 0 && chosen[i - 1] == i - 1 + n - size) --i;
            if (i == 0) return !(done = true);
            ++chosen[i - 1];
            for (std::size_t j = i; j < size; ++j) chosen[j] = chosen[j - 1] + 1;
            return true;
        }
    };
    std::vector<std::shared_ptr<Stream>> streams, pass;  // `pass`: the snapshot of `streams` one pass walks
    std::size_t position = 0;
};

ContactCombinations::ContactCombinations(const std::vector<ContactEvent>& opportunities, std::int64_t max_events,
                                         std::int64_t limit, std::vector<LadderWindow> ladder_windows,
                                         std::function<bool()> cancelled, bool independent_events)
    : state_(std::make_unique<State>()) {
    integer(integer_value(max_events), "maximum combined contacts", 1, 200);
    integer(integer_value(limit), "combination work limit", 1, 2000000);
    State& s = *state_;
    std::set<std::string> seen;
    for (const ContactEvent& event : opportunities) {
        const std::string key = key_of({codec::encode(event.leg.value()), integer_value(event.offset),
                                        codec::encode(event.axis), codec::encode(event.plane.value()),
                                        integer_value(event.direction),
                                        codec::encode(event.role.value_or(ContactRole::contact)),
                                        codec::encode(event.surface.value_or(Nullable<std::string>{})),
                                        codec::encode(event.regions.value()), codec::encode(event.boxes.value())});
        if (seen.insert(key).second) s.pool.push_back(event);
    }
    s.max_events = max_events;
    s.limit = limit;
    s.ladder_windows = std::move(ladder_windows);
    s.cancelled = std::move(cancelled);
    s.independent = independent_events;
    const std::size_t largest = std::min<std::size_t>(static_cast<std::size_t>(max_events), s.pool.size());
    for (std::size_t size = 1; size <= largest; ++size)
        s.streams.push_back(std::make_shared<State::Stream>(State::Stream{size, {}, false, false}));
}

ContactCombinations::~ContactCombinations() = default;

std::optional<std::vector<ContactEvent>> ContactCombinations::next() {
    State& s = *state_;
    while (!s.finished) {
        if (s.position >= s.pass.size()) {
            if (s.streams.empty()) return std::nullopt;
            s.pass = s.streams;
            s.position = 0;
        }
        const std::shared_ptr<State::Stream> stream = s.pass[s.position++];
        if (!stream->next(s.pool.size())) {
            s.streams.erase(std::find(s.streams.begin(), s.streams.end(), stream));
            continue;
        }
        if (s.inspected >= s.limit || (s.cancelled && s.cancelled())) {
            s.finished = true;
            return std::nullopt;
        }
        ++s.inspected;
        std::vector<ContactEvent> chosen;
        for (const std::size_t i : stream->chosen) chosen.push_back(s.pool[i]);
        std::set<std::int64_t> legs;
        std::set<std::pair<std::int64_t, Axis>> slots;
        std::int64_t low = INT64_MAX, high = INT64_MIN;
        for (const ContactEvent& event : chosen) {
            legs.insert(event.leg.value());
            slots.insert({event.offset, event.axis});
            low = std::min(low, event.offset);
            high = std::max(high, event.offset);
        }
        if (legs.size() != 1 || slots.size() != chosen.size()) continue;
        const std::int64_t leg = *legs.begin();
        if (!s.independent && high - low > 1 &&
            std::none_of(s.ladder_windows.begin(), s.ladder_windows.end(), [&](const LadderWindow& w) {
                return w.leg == leg && w.start <= low && high <= w.end;
            }))
            continue;
        try {
            merge_contact_events(chosen);
        } catch (const std::invalid_argument&) {
            continue;
        }
        return chosen;
    }
    return std::nullopt;
}

ContactProfiles generate_contact_profiles(const Num& source_top, const std::optional<Num>& target_top,
                                          const std::vector<ContactEvent>& opportunities, std::int64_t max_inputs,
                                          std::int64_t max_events, std::int64_t limit,
                                          const std::optional<std::vector<bool>>& ladder,
                                          const std::optional<std::vector<bool>>& sneak,
                                          const std::vector<LadderWindow>& ladder_windows,
                                          std::function<bool()> cancelled, std::optional<std::int64_t> max_horizontal) {
    ContactCombinations combinations(opportunities, max_events, limit, ladder_windows, std::move(cancelled), false);
    ContactProfiles out;
    out.work_limit = limit;
    std::set<std::string> seen;
    ContactProfileOptions options;
    options.max_inputs = max_inputs;
    options.ladder = ladder;
    options.sneak = sneak;
    while (std::optional<std::vector<ContactEvent>> chosen = combinations.next()) {
        ++out.attempts;
        if (max_horizontal && std::count_if(chosen->begin(), chosen->end(), [](const ContactEvent& e) {
                                  return e.axis != Axis::y;
                              }) > *max_horizontal)
            continue;
        std::optional<Profile> profile = contact_profile(source_top, target_top, *chosen, options);
        if (!profile) continue;
        Array key;
        for (const ContactEvent& event : *chosen)
            key.push_back(array({integer_value(event.offset), codec::encode(event.axis), integer_value(event.direction),
                                 codec::encode(event.plane.value()),
                                 codec::encode(event.surface.value_or(Nullable<std::string>{})),
                                 codec::encode(event.regions.value())}));
        if (seen.insert(key_of(key)).second) out.profiles.push_back(std::move(*profile));
    }
    return out;
}

}  // namespace pkc
