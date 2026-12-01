#include "pkc/io/capture.hpp"

#include <array>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

using Cell = std::array<std::int64_t, 3>;

Cell cell(const Value& state) {
    const Array& pos = items(at(fields(state), "pos"));
    return {static_cast<std::int64_t>(std::floor(num(pos[0]).value)),
            static_cast<std::int64_t>(std::floor(num(pos[1]).value)),
            static_cast<std::int64_t>(std::floor(num(pos[2]).value))};
}

bool flag(const Object& state, std::string_view key) {  // false when absent, else checked to be a bool
    const Value* value = get(state, key);
    return value && std::get<bool>(value->data);
}

const Value& component(const Value& state, std::string_view key, std::size_t axis) {
    return items(at(fields(state), key))[axis];
}

}  // namespace

Problem attach_capture(const Value& request, const Value& capture, std::optional<std::int64_t> start_tick) {
    const Value* version = is_object(capture) ? get(fields(capture), "mcVersion") : nullptr;
    if (!version || !std::holds_alternative<std::string>(version->data) || as_text(*version).rfind("1.8.", 0) != 0)
        fail("Captured ladder physics currently requires Minecraft 1.8.x");
    const Object& recorded = fields(capture);
    Object result = fields(to_value(prepare_problem(request)));
    const std::int64_t n = as_int(at(result, "ticks"));
    const Value* source = get(result, "source");
    if (source && !is_object(*source)) fail("Captured state attachment requires object source metadata");
    Object metadata = source ? fields(*source) : Object{};
    Value start_value = integer_value(0);
    if (start_tick) {
        start_value = integer_value(*start_tick);
    } else if (const Value* recorded_start = get(metadata, "startTick")) {
        start_value = *recorded_start;
    }
    const Value* states_value = get(recorded, "debug");
    const Value* rows_value = get(recorded, "rows");
    const Value empty = array({});
    if (!states_value) states_value = &empty;
    if (!rows_value) rows_value = &empty;
    if (!is_list(*states_value) || !is_list(*rows_value)) fail("Captured debug states and rows must be lists");
    const Array& states = items(*states_value);
    const Array& rows = items(*rows_value);
    const auto count = [](const Array& values) { return static_cast<std::int64_t>(values.size()); };
    const std::int64_t* start_held = std::get_if<std::int64_t>(&start_value.data);
    if (!start_held || *start_held < 0 || *start_held + n >= count(states) || *start_held + n > count(rows))
        fail("Capture does not cover every requested state and input");
    const std::int64_t start = *start_held;
    for (const Value& state : states) {
        if (!is_object(state)) fail("Captured states require an onGround flag");
        const Object& s = fields(state);
        const Value* ground = get(s, "onGround");
        if (!ground || !std::holds_alternative<bool>(ground->data)) fail("Captured states require an onGround flag");
        for (const char* key : {"pos", "vel"}) {
            const Value* vector = get(s, key);
            if (!vector || !is_list(*vector) || items(*vector).size() != 3)
                fail("Captured states require three-dimensional position/velocity");
            for (const Value& value : items(*vector)) number(value, std::string("captured ") + key);
        }
        const Value* wall = get(s, "wallCollision");
        if (wall && !std::holds_alternative<bool>(wall->data)) fail("Captured horizontal collision must be a boolean");
    }
    for (std::int64_t i = 0; i < start + n; ++i) {
        const Value* keys = is_object(rows[i]) ? get(fields(rows[i]), "keys") : nullptr;
        if (!is_object(rows[i]) || (keys && !is_list(*keys))) fail("Captured input keys must be a list");
    }
    const Value& initial = states[start];
    const Array& position = items(at(result, "position"));
    const Array& velocity = items(at(result, "velocity"));
    for (std::size_t axis = 0; axis < 2; ++axis) {
        const std::size_t source_axis = axis ? 2 : 0;
        if (std::fabs(num(position[axis]).value - num(component(initial, "pos", source_axis)).value) > kTolerance ||
            std::fabs(num(velocity[axis]).value - num(component(initial, "vel", source_axis)).value) > kTolerance)
            fail("Capture and compiled initial position/velocity disagree");
    }
    std::vector<std::int64_t> climbs;
    std::set<Cell> cells;
    for (std::int64_t t = 0; t < count(states); ++t) {
        if (is_truthy(get_or_null(fields(states[t]), "wallCollision")) &&
            std::fabs(num(component(states[t], "vel", 1)).value - kClimbCarry) <= 1e-9) {
            climbs.push_back(t);
            cells.insert(cell(states[t]));
        }
    }
    std::set<std::int64_t> explicit_ticks;
    const Value* authored = get(recorded, "angleSolver");
    const Value* ticks = authored && is_object(*authored) ? get(fields(*authored), "ticks") : nullptr;
    if ((authored && !is_object(*authored)) || (ticks && !is_list(*ticks)))
        fail("Captured angleSolver ticks must be a list in an object");
    if (ticks) {
        for (const Value& row : items(*ticks)) {
            const Value* override_value = is_object(row) ? get(fields(row), "override") : nullptr;
            if (!is_object(row) || (override_value && !is_object(*override_value)))
                fail("Captured solver ticks and overrides must be objects");
            if (!override_value) continue;
            const Value& medium = get_or_null(fields(*override_value), "medium");
            if (!std::holds_alternative<std::string>(medium.data) || as_text(medium) != "LADDER") continue;
            const std::int64_t* tick = std::get_if<std::int64_t>(&get_or_null(fields(row), "tick").data);
            if (!tick) fail("Captured ladder tick must be an integer");
            if (0 <= *tick && *tick < count(states)) {
                explicit_ticks.insert(*tick);
                cells.insert(cell(states[*tick]));
            }
        }
    }
    std::vector<bool> ladder;
    Array ladder_ticks, reference_position, reference_velocity, recorded_collision;
    for (std::int64_t t = 0; t <= n; ++t) {
        const Value& state = states[start + t];
        ladder.push_back(cells.count(cell(state)) || explicit_ticks.count(start + t));
        ladder_ticks.push_back(boolean(ladder.back()));
        reference_position.push_back(component(state, "pos", 1));
        reference_velocity.push_back(component(state, "vel", 1));
        recorded_collision.push_back(boolean(flag(fields(state), "wallCollision")));
    }
    const Object& first = fields(initial);
    Object config{{"profile", text("minecraft-1.8.9")},
                  {"position", component(initial, "pos", 1)},
                  {"velocity", component(initial, "vel", 1)},
                  {"onGround", at(first, "onGround")},
                  {"previousHorizontalCollision", boolean(flag(first, "wallCollision"))},
                  {"threshold", real(0.005)},
                  {"jumpVelocity", array({})},
                  {"sneak", array({})},
                  {"contacts", array({})},
                  {"referencePosition", array(reference_position)},
                  {"referenceVelocity", array(reference_velocity)}};
    Array jumps, sneak, contacts;
    for (std::int64_t t = 0; t < n; ++t) {
        const Object& row = fields(rows[start + t]);
        const Object& before = fields(states[start + t]);
        const Object& after = fields(states[start + t + 1]);
        const Value& keys_value = get_or_null(row, "keys");
        const Array keys = is_null(keys_value) ? Array{} : items(keys_value);
        const Value* boost_value = get(row, "jumpBoostAmplifier");
        const std::int64_t* boost = boost_value ? std::get_if<std::int64_t>(&boost_value->data) : nullptr;
        if (boost_value && (!boost || *boost < 0)) fail("Captured jump boost must be a nonnegative integer");
        const double amplifier = boost ? static_cast<double>(*boost) : 0.;
        const bool jumping = std::get<bool>(at(before, "onGround").data) && contains(keys, text("JUMP"));
        jumps.push_back(jumping ? real(f32(0.42) + f32(f32(amplifier) * f32(0.1))) : kNull);
        sneak.push_back(boolean(contains(keys, text("SNEAK"))));
        put(config, "jumpVelocity", array(jumps));
        put(config, "sneak", array(sneak));
        const Nullable<Num> impulse = is_null(jumps.back()) ? Nullable<Num>{} : Nullable<Num>{num(jumps.back())};
        const double raw = vertical_move(num(at(config, "threshold")), impulse, is_truthy(sneak.back()),
                                         num(component(states[start + t], "vel", 1)), ladder[t])
                               .value;
        const double actual = num(component(states[start + t + 1], "pos", 1)).value -
                              num(component(states[start + t], "pos", 1)).value;
        if (std::fabs(raw - actual) > kTolerance) {
            const Num reset = vertical_carry(flt(0.), ladder[t + 1], flag(after, "wallCollision"));
            if (std::fabs(num(component(states[start + t + 1], "vel", 1)).value - reset.value) > kTolerance)
                fail("Unresolved vertical event at captured movement " + std::to_string(start + t));
            const bool step = (std::get<bool>(at(before, "onGround").data) || raw < 0) && actual > std::max(raw, 0.) &&
                              actual <= f32(0.6) + kTolerance;
            Object contact{{"state", integer_value(t + 1)},
                           {"plane", component(states[start + t + 1], "pos", 1)},
                           {"direction", integer_value(step || raw < actual ? -1 : 1)}};
            if (step) put(contact, "step", boolean(true));
            contacts.push_back(object(std::move(contact)));
            put(config, "contacts", array(contacts));
        }
    }
    put(result, "ladderTicks", array(ladder_ticks));
    put(result, "vertical", object(config));
    Array climb_states, known_cells;
    for (const std::int64_t t : climbs)
        if (start <= t && t <= start + n) climb_states.push_back(integer_value(t));
    for (const Cell& c : cells)
        known_cells.push_back(array({integer_value(c[0]), integer_value(c[1]), integer_value(c[2])}));
    put(metadata, "ladderCapture",
        object({{"method", text("recorded climb carry and climb-proven voxel membership")},
                {"climbStates", array(climb_states)},
                {"knownClimbableCells", array(known_cells)},
                {"recordedHorizontalCollision", array(recorded_collision)},
                {"prescribedVerticalContacts", integer_value(static_cast<std::int64_t>(contacts.size()))},
                {"captureDataSha256", text(sha256_hex(dumps(capture, true, true)))},
                {"model", text("prescribed ladder, horizontal and vertical contacts; fixed recorded Y reference")}}));
    put(result, "source", object(std::move(metadata)));
    return prepare_problem(object(std::move(result)));
}

}  // namespace pkc
