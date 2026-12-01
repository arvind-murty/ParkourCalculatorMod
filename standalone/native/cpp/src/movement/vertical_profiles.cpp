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

std::vector<Nullable<Num>> impulse_list(const Value& jump, std::size_t ticks) {
    if (is_null(jump)) return std::vector<Nullable<Num>>(ticks);
    std::vector<Nullable<Num>> out;
    for (const auto& v : items(jump))
        out.push_back(is_null(v) ? Nullable<Num>{} : Nullable<Num>{number(v, "jump impulse")});
    return out;
}

ProfileTimeline profile_timeline(const Object& profile) {
    ProfileTimeline out;
    out.duration = as_int(at(profile, "duration"));
    if (const Value* cases = get(profile, "caseEvents")) out.case_events = case_events_from_value(*cases);
    if (const Value* events = get(profile, "contactEvents")) out.contact_events = contact_events_from_value(*events);
    if (const Value* event = get(profile, "ceilingEvent"); event && is_truthy(*event))
        out.ceiling_event = as_int(at(fields(*event), "offset"));
    out.jump = flag_list(at(profile, "jump"), "jump");
    out.grounded = flag_list(at(profile, "grounded"), "grounded");
    if (const Value* sneak = get(profile, "sneak")) out.sneak = flag_list(*sneak, "Sneak");
    return out;
}

}  // namespace pkc
