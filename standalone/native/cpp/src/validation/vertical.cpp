// The plan's vertical schedule replayed through the request checks and the numerical replay on a synthetic horizontal
// problem (x advances .1 per tick, .05 into each hit state).
#include "pkc/validation/vertical.hpp"

#include <set>

#include "../schema.hpp"
#include "../scene/records.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

Value slice(const Array& values, std::int64_t first, std::int64_t end) {  // the items in [first, end), clamped
    const auto size = static_cast<std::int64_t>(values.size());
    first = std::min(std::max(first, std::int64_t{0}), size);
    end = std::min(std::max(end, first), size);
    return array(Array(values.begin() + first, values.begin() + end));
}

bool is_program(const Object& profile) {
    const Value* composition = get(profile, "composition");
    return composition && std::holds_alternative<std::string>(composition->data) &&
           as_text(*composition) == "movement_program";
}

}  // namespace

VerticalCheck validate_vertical_schedule(const Route& route, const Value& profiles_value, const Plan& plan) {
    const Array& profiles = items(profiles_value);
    const std::int64_t n = plan.ticks;
    const std::vector<PlanEvent>& events = plan.events;
    const std::size_t pairs = std::min(events.size(), profiles.size());
    Array contacts;
    for (std::size_t i = 0; i < pairs; ++i) {
        const PlanEvent& event = events[i];
        const Object& profile = fields(profiles[i]);
        const std::int64_t jump = event.jump;
        if (event.landing.value)
            for (const auto& contact : items(at(profile, "contacts")))
                contacts.push_back(object(with(fields(contact), "state",
                                               value(add(whole(jump), num(at(fields(contact), "state")))))));
        for (std::int64_t tick = event.landed; tick < jump; ++tick)
            contacts.push_back(object({{"state", integer_value(tick + 1)},
                                       {"plane", items(at(profile, "position"))[0]},
                                       {"direction", integer_value(-1)}}));
    }
    Array tagged;
    for (const auto& c : contacts) tagged.push_back(object(with(fields(c), "axis", integer_value(1))));
    if (plan.vertical_contacts) tagged.insert(tagged.end(), plan.vertical_contacts->begin(), plan.vertical_contacts->end());
    Array untagged;
    for (const auto& c : merge_contacts(tagged, false)) {
        Object fields_without_axis = fields(c);
        erase(fields_without_axis, "axis");
        untagged.push_back(object(std::move(fields_without_axis)));
    }
    std::vector<VerticalContact> merged = vertical_contacts_from_value(array(std::move(untagged)));
    VerticalSetup vertical;
    vertical.profile = "minecraft-1.8.9";
    vertical.position = route.initial.position[1];
    vertical.velocity = route.initial.velocity[1];
    vertical.threshold = route.physics_threshold.value_or(Num{.005, false});
    for (bool j : plan.jump) vertical.jump_velocity.push_back({j ? std::optional<Num>(flt(kJumpVelocity)) : std::nullopt});
    vertical.sneak = plan.sneak.value_or(std::vector<bool>(n, false));
    vertical.contacts = std::move(merged);
    std::set<std::int64_t> hit_states;
    for (const auto& c : plan.contacts) hit_states.insert(as_int(at(fields(c), "state")));
    double x = 0.;
    Array synthetic_hits;
    for (std::int64_t t = 0; t < n; ++t) {
        const bool hit = hit_states.count(t + 1);
        x += hit ? .05 : .1;
        if (hit)
            synthetic_hits.push_back(object({{"state", integer_value(t + 1)}, {"axis", integer_value(0)},
                                             {"direction", integer_value(1)}, {"plane", real(x)}}));
    }
    const Value vertical_value = to_value(vertical);
    const Problem problem = prepare_problem(object({
        {"version", integer_value(1)},
        {"ticks", integer_value(n)},
        {"position", array({integer_value(0), integer_value(0)})},
        {"velocity", array({integer_value(0), integer_value(0)})},
        {"magnitude", array(Array(n, real(.1)))},
        {"friction", array(Array(n, integer_value(0)))},
        {"base", array(Array(n, integer_value(0)))},
        {"yaw", array(Array(n, integer_value(0)))},
        {"contacts", array(std::move(synthetic_hits))},
        {"ladderTicks", plan.ladder_ticks ? booleans(*plan.ladder_ticks) : array(Array(n + 1, boolean(false)))},
        {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(n)}})},
        {"vertical", vertical_value},
    }));
    const Value checked_value = to_value(validate(problem, numbers(problem.yaw)));
    const Object& checked = fields(checked_value);
    bool terminal_ground = true;
    if (!profiles.empty() && plan.stage == "jump") {
        // the profile of the plan's last event; no events reads the last profile.
        const std::size_t last = events.empty() ? profiles.size() - 1 : events.size() - 1;
        const Object& last_profile = fields(profiles.at(last));
        if (is_program(last_profile)) terminal_ground = is_truthy(items(at(last_profile, "grounded")).back());
    }
    bool matched = true;
    const Array& y = items(at(checked, "y"));
    const Array& vy = items(at(checked, "vy"));
    for (std::size_t i = 0; i < pairs; ++i) {
        const PlanEvent& event = events[i];
        const Object& profile = fields(profiles[i]);
        if (is_program(profile) && event.landing.value) {
            const std::int64_t first = event.jump, end = *event.landing.value + 1;
            matched = matched && json_equal(slice(y, first, end), at(profile, "position")) &&
                      json_equal(slice(vy, first, end), at(profile, "velocity"));
        }
    }
    std::vector<bool> grounded = plan.grounded;
    grounded.push_back(terminal_ground);
    const Value expected_ground = booleans(grounded);
    const bool feasible = matched && is_truthy(at(checked, "feasible")) &&
                          json_equal(at(checked, "onGround"), expected_ground);
    return VerticalCheck{feasible, std::move(vertical), codec::from_value<std::vector<Num>>(at(checked, "y"), "y"),
                         codec::from_value<std::vector<Num>>(at(checked, "vy"), "vy"),
                         codec::from_value<std::vector<bool>>(at(checked, "onGround"), "onGround")};
}

Value to_value(const VerticalCheck& check) {
    return object({{"feasible", boolean(check.feasible)},
                   {"vertical", to_value(check.vertical)},
                   {"y", numbers(check.y)},
                   {"vy", numbers(check.vy)},
                   {"onGround", booleans(check.on_ground)}});
}

VerticalSetup with_reference(const VerticalCheck& check) {
    VerticalSetup setup = check.vertical;
    setup.reference_position = check.y;
    setup.reference_velocity = check.vy;
    return setup;
}

}  // namespace pkc
