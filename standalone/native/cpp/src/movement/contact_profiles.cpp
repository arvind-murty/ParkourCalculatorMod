#include "pkc/movement/contact_profiles.hpp"

#include <algorithm>
#include <map>
#include <set>

#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

int axis_index(const std::string& axis) { return axis == "X" ? 0 : axis == "Y" ? 1 : 2; }

std::vector<std::int64_t> all_members(const Array& solids) {
    std::vector<std::int64_t> members;
    for (std::size_t i = 0; i < solids.size(); ++i) members.push_back(static_cast<std::int64_t>(i));
    return members;
}

// A ladder geometry option's collision solids (its events carry them: it has no face table).
Object member_boxes(const Array& solids, const Face& option) {
    Array boxes;
    for (const std::int64_t i : option.members) boxes.push_back(solids.at(static_cast<std::size_t>(i)));
    return {{"boxes", array(std::move(boxes))}};
}

std::string solid_names(const Face& option, const std::optional<Array>& block_ids) {
    std::set<std::string> names;
    for (const std::int64_t i : option.members)
        names.insert(block_ids && !block_ids->empty() ? as_text(block_ids->at(static_cast<std::size_t>(i)))
                                                      : "solid:" + std::to_string(i));
    std::string joined;
    for (const std::string& name : names) joined += (joined.empty() ? "" : "+") + name;
    return joined;
}

bool is_text(const Value& value, const char* expected) {
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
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

std::vector<Face> solid_contact_options(const Array& solids, int axis, std::int64_t sign, const Value& clearance,
                                              const std::vector<std::int64_t>& members) {
    const SceneGeometry geometry(array(solids));
    std::vector<Face> out;
    const Value options = geometry.contact_options(axis, sign, clearance, members);  // held: items() refers into it
    for (const Value& row_value : items(options)) {
        const Array& row = items(row_value);
        Face option;  // no face table here (ladder geometry): id, plane, members and regions only
        option.id = as_text(row[0]);
        option.axis = axis;
        option.sign = sign;
        option.plane = row[1];
        option.regions = items(row[3]);
        for (const Value& m : items(row[2])) option.members.push_back(as_int(m));
        out.push_back(std::move(option));
    }
    return out;
}

std::pair<double, double> wall_heights(const Array& region, const std::string& axis) {
    return axis == "X" ? std::pair{num(region[0]).value, num(region[2]).value}
                       : std::pair{num(region[1]).value, num(region[3]).value};
}

std::vector<Face> ceiling_options(const Array& solids) {
    return solid_contact_options(solids, 1, -1, real(kSolverMargin), all_members(solids));
}

Array ceiling_opportunities(const Array& solids, std::int64_t horizon) {
    const std::vector<Face> options = ceiling_options(solids);
    Array out;
    for (std::int64_t tick = 0; tick < horizon; ++tick)
        for (const Face& option : options)
            out.push_back(contact_event(option, "Y", 1, tick, "ceiling",
                                        with(member_boxes(solids, option), "blockId", text(solid_names(option, std::nullopt)))));
    return out;
}

Array ceiling_sequence(const Array& solids, const Object& schedule, const Face& option, std::int64_t start) {
    const std::int64_t n = as_int(at(schedule, "ticks"));
    const Object& trace = fields(at(schedule, "trace"));
    Object config = fields(at(trace, "vertical"));
    Array contacts;
    for (const Value& c : items(at(config, "contacts"))) {
        const Object& contact = fields(c);
        if (num(at(contact, "direction")).value > 0 || is_truthy(get_or_null(contact, "step")) ||
            is_truthy(get_or_null(contact, "case")))
            contacts.push_back(c);
    }
    put(config, "contacts", array(contacts));
    std::vector<std::optional<Num>> jumps;
    for (const Value& j : items(at(config, "jumpVelocity"))) jumps.push_back(is_null(j) ? std::nullopt : std::optional<Num>(num(j)));
    std::vector<bool> sneak;
    for (const Value& s : items(at(config, "sneak"))) sneak.push_back(is_truthy(s));
    const Num threshold = num(at(config, "threshold"));
    const Array& ladder = items(at(schedule, "ladderTicks"));
    const Array& hit = items(at(trace, "hit"));
    Num y = num(items(at(trace, "position"))[0]), vy = num(items(at(trace, "velocity"))[0]);
    bool ground = is_truthy(items(at(trace, "onGround"))[0]);
    const double plane = num(option.plane).value;
    Array selected;
    for (std::int64_t tick = 0; tick < n; ++tick) {
        const bool on_ladder = is_truthy(ladder.at(static_cast<std::size_t>(tick)));
        const double move = num(vertical_move(config, tick, value(vy), on_ladder)).value;
        if (tick >= start && move > 0 && y.value <= plane && plane < y.value + move) {
            const Value* existing = nullptr;
            for (const Value& c : contacts)
                if (as_int(at(fields(c), "state")) == tick + 1) {
                    existing = &c;
                    break;
                }
            if (existing && (!json_equal(at(fields(*existing), "plane"), option.plane) ||
                             !json_equal(at(fields(*existing), "direction"), integer_value(1))))
                return {};
            if (!existing) {
                contacts.push_back(object({{"state", integer_value(tick + 1)}, {"plane", option.plane},
                                           {"direction", integer_value(1)}}));
                put(config, "contacts", array(contacts));
            }
            selected.push_back(contact_event(option, "Y", 1, tick, "ceiling", member_boxes(solids, option)));
        }
        const StepResult step = vertical_step(vertical_rows(contacts), jumps, sneak, threshold, tick, y, vy, on_ladder,
                                              ground, 0);
        if (step.failed) return {};
        y = step.proposed;
        ground = step.ground;
        vy = vertical_carry(step.carry, is_truthy(ladder.at(static_cast<std::size_t>(tick + 1))),
                            is_truthy(hit.at(static_cast<std::size_t>(tick))));
    }
    return selected;
}

Value contact_profile(const Value& source_top, const Value& target_top, const Array& events,
                      const ContactProfileOptions& options) {
    const std::int64_t n = options.max_inputs;
    Array ladder = options.ladder ? *options.ladder : Array(static_cast<std::size_t>(n + 1), boolean(false));
    Array sneak = options.sneak ? *options.sneak : Array(static_cast<std::size_t>(n), boolean(false));
    while (static_cast<std::int64_t>(ladder.size()) < n + 1) ladder.push_back(boolean(false));
    while (static_cast<std::int64_t>(sneak.size()) < n) sneak.push_back(boolean(false));
    Array hit(static_cast<std::size_t>(n), boolean(false)), vertical;
    for (const Value& e : events) {
        const Object& event = fields(e);
        const std::int64_t tick = as_int(at(event, "offset"));
        if (tick < 0 || tick >= n) return kNull;
        if (as_text(at(event, "axis")) == "Y") {
            Object row{{"state", integer_value(tick + 1)}, {"plane", at(event, "plane")}, {"direction", at(event, "direction")}};
            if (is_text(get_or_null(event, "role"), "step")) put(row, "step", boolean(true));
            vertical.push_back(object(std::move(row)));
        } else {
            hit[static_cast<std::size_t>(tick)] = boolean(true);
        }
    }
    Array jump{options.jump_at_start ? real(f32(.42)) : kNull};
    for (std::int64_t t = 1; t < n; ++t) jump.push_back(kNull);
    const Value velocity = is_null(options.initial_velocity) ? real(-kGravity * kYDrag) : options.initial_velocity;
    Value trace_value;
    try {
        trace_value = trace_ladder_schedule(
            object({{"position", source_top}, {"velocity", velocity}, {"onGround", boolean(options.initial_ground)}}),
            array(Array(ladder.begin(), ladder.begin() + n + 1)), array(Array(sneak.begin(), sneak.begin() + n)),
            array(hit), array(jump), target_top, integer_value(options.min_landing_state), array(vertical), kNull, true,
            real(.005));
    } catch (const std::invalid_argument&) {
        return kNull;
    }
    const Object& trace = fields(trace_value);
    const std::int64_t ticks = as_int(at(trace, "ticks"));
    if (as_text(at(trace, "status")) != (is_null(target_top) ? "simulated" : "landed")) return kNull;
    for (const Value& e : events)
        if (as_int(at(fields(e), "offset")) >= ticks) return kNull;
    const Array& position = items(at(trace, "position"));
    Array checked;
    for (const Value& e : events) {
        Object event = fields(e);
        const std::string& axis = as_text(at(event, "axis"));
        if (axis != "Y") {
            const double y = num(position.at(static_cast<std::size_t>(as_int(at(event, "offset")) + 1))).value;
            Array regions;
            for (const Value& r : items(at(event, "regions"))) {
                const auto [lo, hi] = wall_heights(items(r), axis);
                if (lo < y && y < hi) regions.push_back(r);
            }
            if (regions.empty()) return kNull;
            put(event, "regions", array(regions));
        }
        checked.push_back(object(std::move(event)));
    }
    const Object& vertical_trace = fields(at(trace, "vertical"));
    Array jumped;
    for (const Value& v : items(at(vertical_trace, "jumpVelocity"))) jumped.push_back(boolean(!is_null(v)));
    return object({{"duration", integer_value(ticks)},
                   {"landingPhase", text("pre")},
                   {"position", at(trace, "position")},
                   {"velocity", at(trace, "velocity")},
                   {"grounded", at(trace, "onGround")},
                   {"contacts", at(vertical_trace, "contacts")},
                   {"jump", array(jumped)},
                   {"sneak", at(trace, "sneak")},
                   {"ladderTicks", at(trace, "ladderTicks")},
                   {"contactEvents", array(checked)}});
}

Array contact_opportunities(const Array& solids, std::int64_t horizon, const std::optional<Array>& block_ids,
                            bool ceilings, bool horizontal) {
    struct Directed {
        std::string axis;
        std::int64_t direction;
        Face option;
    };
    std::vector<Directed> faces;
    for (const std::int64_t direction : {1, -1})
        for (const char* axis : {"X", "Z", "Y"}) {
            const bool y = std::string(axis) == "Y";
            if (!((!y && horizontal) || (y && ceilings && direction > 0))) continue;
            for (Face& option : solid_contact_options(solids, axis_index(axis), -direction, real(kSolverMargin),
                                                            all_members(solids)))
                faces.push_back({axis, direction, std::move(option)});
        }
    Array out;
    for (std::int64_t tick = 0; tick < horizon; ++tick)
        for (const Directed& face : faces)
            out.push_back(contact_event(face.option, face.axis, face.direction, tick, face.axis == "Y" ? "ceiling" : "contact",
                                        with(member_boxes(solids, face.option), "blockId",
                                             text(solid_names(face.option, block_ids)))));
    return out;
}

struct ContactCombinations::State {
    Array pool;
    std::int64_t max_events = 3, limit = 1000, inspected = 0;
    Array ladder_windows;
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

ContactCombinations::ContactCombinations(const Array& opportunities, std::int64_t max_events, std::int64_t limit,
                                         Array ladder_windows, std::function<bool()> cancelled, bool independent_events)
    : state_(std::make_unique<State>()) {
    integer(integer_value(max_events), "maximum combined contacts", 1, 200);
    integer(integer_value(limit), "combination work limit", 1, 2000000);
    State& s = *state_;
    std::set<std::string> seen;
    for (const Value& e : opportunities) {
        const Object& event = fields(e);
        const Value* role = get(event, "role");
        const std::string key = key_of({at(event, "offset"), at(event, "axis"), at(event, "plane"),
                                        at(event, "direction"), role ? *role : text("contact"),
                                        get_or_null(event, "face"), at(event, "regions"), at(event, "boxes")});
        if (seen.insert(key).second) s.pool.push_back(e);
    }
    s.max_events = max_events;
    s.limit = limit;
    s.ladder_windows = std::move(ladder_windows);
    s.cancelled = std::move(cancelled);
    s.independent = independent_events;
    const std::size_t largest = std::min<std::size_t>(static_cast<std::size_t>(max_events), s.pool.size());
    for (std::size_t size = 1; size <= largest; ++size) s.streams.push_back(std::make_shared<State::Stream>(State::Stream{size, {}, false, false}));
}

ContactCombinations::~ContactCombinations() = default;

std::optional<Array> ContactCombinations::next() {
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
        Array chosen;
        for (const std::size_t i : stream->chosen) chosen.push_back(s.pool[i]);
        std::set<std::pair<std::int64_t, std::string>> slots;
        std::int64_t low = INT64_MAX, high = INT64_MIN;
        for (const Value& e : chosen) {
            const Object& event = fields(e);
            const std::int64_t offset = as_int(at(event, "offset"));
            slots.insert({offset, as_text(at(event, "axis"))});
            low = std::min(low, offset);
            high = std::max(high, offset);
        }
        if (slots.size() != chosen.size()) continue;
        if (!s.independent && high - low > 1 &&
            std::none_of(s.ladder_windows.begin(), s.ladder_windows.end(), [&](const Value& w) {
                const Object& window = fields(w);
                return as_int(at(window, "start")) <= low && high <= as_int(at(window, "end"));
            }))
            continue;
        Array stated;
        for (const Value& e : chosen)
            stated.push_back(object(with(fields(e), "state", integer_value(as_int(at(fields(e), "offset")) + 1))));
        try {
            merge_contacts(stated, false);
        } catch (const std::invalid_argument&) {
            continue;
        }
        return chosen;
    }
    return std::nullopt;
}

Value generate_contact_profiles(const Value& source_top, const Value& target_top, const Array& opportunities,
                                std::int64_t max_inputs, std::int64_t max_events, std::int64_t limit,
                                const std::optional<Array>& ladder, const std::optional<Array>& sneak,
                                const Array& ladder_windows, std::function<bool()> cancelled,
                                std::optional<std::int64_t> max_horizontal) {
    ContactCombinations combinations(opportunities, max_events, limit, ladder_windows, std::move(cancelled), false);
    Array profiles;
    std::set<std::string> seen;
    std::int64_t attempts = 0;
    ContactProfileOptions options;
    options.max_inputs = max_inputs;
    options.ladder = ladder;
    options.sneak = sneak;
    while (std::optional<Array> chosen = combinations.next()) {
        ++attempts;
        if (max_horizontal &&
            std::count_if(chosen->begin(), chosen->end(), [](const Value& e) { return as_text(at(fields(e), "axis")) != "Y"; }) >
                *max_horizontal)
            continue;
        const Value profile = contact_profile(source_top, target_top, *chosen, options);
        if (is_null(profile)) continue;
        Array key;
        for (const Value& e : *chosen) {
            const Object& event = fields(e);
            key.push_back(array({at(event, "offset"), at(event, "axis"), at(event, "direction"), at(event, "plane"),
                                 get_or_null(event, "face"), at(event, "regions")}));
        }
        if (seen.insert(key_of(key)).second) profiles.push_back(profile);
    }
    return object({{"profiles", array(profiles)},
                   {"attempts", integer_value(attempts)},
                   {"workLimit", integer_value(limit)},
                   {"complete", boolean(false)},
                   {"scope", text("bounded_event_combinations_without_route_specific_pruning")}});
}

}  // namespace pkc
