// The JSON inputs of a ladder schedule's vertical trace.
#include "pkc/movement/vertical_profiles.hpp"

#include <algorithm>

#include "../program_records.hpp"
#include "../schema.hpp"

namespace pkc {

ScalarState initial_y_state(const Value& initial) {
    if (!is_object(initial) || std::any_of(fields(initial).begin(), fields(initial).end(), [](const auto& f) {
            return f.first != "position" && f.first != "velocity" && f.first != "onGround" &&
                   f.first != "previousHorizontalCollision";
        }))
        fail("Supply a scalar initial Y state");
    const Object& start = fields(initial);
    ScalarState out;
    out.position = number(get_or_null(start, "position"), "initial Y");
    out.velocity = number(get_or_null(start, "velocity"), "initial VY");
    const Value* ground = get(start, "onGround");
    const Value* previous = get(start, "previousHorizontalCollision");
    if ((ground && !std::holds_alternative<bool>(ground->data)) ||
        (previous && !std::holds_alternative<bool>(previous->data)))
        fail("Initial ground/collision flags must be boolean");
    out.on_ground = ground && std::get<bool>(ground->data);
    out.previous_horizontal_collision = previous && std::get<bool>(previous->data);
    return out;
}

std::vector<bool> flag_list(const Value& values, const std::string& name, std::optional<std::size_t> length) {
    if (!is_list(values) || std::any_of(items(values).begin(), items(values).end(), [](const Value& v) {
            return !std::holds_alternative<bool>(v.data);
        }))
        fail(name + " must contain booleans");
    if (length && items(values).size() != *length) fail(name + " has the wrong length");
    std::vector<bool> out;
    for (const auto& v : items(values)) out.push_back(std::get<bool>(v.data));
    return out;
}

std::vector<std::optional<double>> impulse_list(const Value& jump, std::size_t ticks) {
    if (is_null(jump)) return std::vector<std::optional<double>>(ticks);
    std::vector<std::optional<double>> out;
    for (const auto& v : items(jump))
        out.push_back(is_null(v) ? std::optional<double>{} : std::optional<double>{number(v, "jump impulse")});
    return out;
}

}  // namespace pkc
