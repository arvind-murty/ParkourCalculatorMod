// The plan's vertical schedule replayed through the request checks and the numerical replay on a synthetic horizontal
// problem (x advances .1 per tick, .05 into each hit state).
#include "pkc/validation/vertical.hpp"

#include <set>

#include "../schema.hpp"
#include "../scene/records.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether values[first, end) (clamped) equals `expected` value by value.
bool slice_equals(const std::vector<Num>& values, std::int64_t first, std::int64_t end,
                  const std::vector<Num>& expected) {
    const auto size = static_cast<std::int64_t>(values.size());
    first = std::min(std::max(first, std::int64_t{0}), size);
    end = std::min(std::max(end, first), size);
    return std::equal(values.begin() + first, values.begin() + end, expected.begin(), expected.end(),
                      [](const Num& a, const Num& b) { return a.value == b.value; });
}

bool is_program(const Profile& profile) { return profile.composition == "movement_program"; }

}  // namespace

VerticalCheck validate_vertical_schedule(const Route& route, const std::vector<LegProfile>& profiles,
                                         const Plan& plan) {
    const std::int64_t n = plan.ticks;
    const std::vector<PlanEvent>& events = plan.events;
    const std::size_t pairs = std::min(events.size(), profiles.size());
    std::vector<VerticalContact> contacts;
    for (std::size_t i = 0; i < pairs; ++i) {
        const PlanEvent& event = events[i];
        const Profile& profile = profiles[i].profile;
        const std::int64_t jump = event.jump;
        if (event.landing.value)
            for (VerticalContact contact : profile.contacts) {
                contact.state += jump;
                contacts.push_back(std::move(contact));
            }
        for (std::int64_t tick = event.landed; tick < jump; ++tick)
            contacts.push_back({tick + 1, -1, profile.position.at(0)});
    }
    if (plan.vertical_contacts)
        contacts.insert(contacts.end(), plan.vertical_contacts->begin(), plan.vertical_contacts->end());
    std::vector<VerticalContact> merged = merge_vertical_contacts(contacts);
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
    const auto ticks = static_cast<std::size_t>(n);
    Problem problem;
    problem.ticks = n;
    problem.position = problem.velocity = {whole(0), whole(0)};
    problem.magnitude = std::vector<Num>(ticks, flt(.1));
    problem.friction = problem.base = problem.yaw = std::vector<Num>(ticks, whole(0));
    double x = 0.;
    for (std::int64_t t = 0; t < n; ++t) {
        const bool hit = hit_states.count(t + 1);
        x += hit ? .05 : .1;
        if (hit) problem.contacts.push_back({t + 1, 0, flt(x), whole(1)});
    }
    problem.ladder_ticks = plan.ladder_ticks.value_or(std::vector<bool>(ticks + 1, false));
    problem.objective = {"X", "MAX", std::nullopt, n};
    problem.vertical = vertical;
    Candidate checked = validate(problem, problem.yaw);
    bool terminal_ground = true;
    if (!profiles.empty() && plan.stage == "jump") {
        // the profile of the plan's last event; no events reads the last profile.
        const std::size_t last = events.empty() ? profiles.size() - 1 : events.size() - 1;
        const Profile& last_profile = profiles.at(last).profile;
        if (is_program(last_profile)) terminal_ground = last_profile.grounded.back();
    }
    bool matched = true;
    std::vector<Num> y = checked.y.value(), vy = checked.vy.value();
    std::vector<bool> on_ground = checked.on_ground.value();
    for (std::size_t i = 0; i < pairs; ++i) {
        const PlanEvent& event = events[i];
        const Profile& profile = profiles[i].profile;
        if (is_program(profile) && event.landing.value) {
            const std::int64_t first = event.jump, end = *event.landing.value + 1;
            matched = matched && slice_equals(y, first, end, profile.position) &&
                      slice_equals(vy, first, end, profile.velocity);
        }
    }
    std::vector<bool> grounded = plan.grounded;
    grounded.push_back(terminal_ground);
    const bool feasible = matched && checked.feasible && on_ground == grounded;
    return VerticalCheck{feasible, std::move(vertical), std::move(y), std::move(vy), std::move(on_ground)};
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
