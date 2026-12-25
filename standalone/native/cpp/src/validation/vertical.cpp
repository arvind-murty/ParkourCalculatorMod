// The plan's vertical schedule replayed through the request checks and the numerical replay on a synthetic horizontal
// problem (x advances .1 per tick, .05 into each hit state).
#include "pkc/validation/vertical.hpp"

#include <set>

#include "../schema.hpp"
#include "candidate_records.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// Whether values[first, end) (clamped) equals `expected` value by value.
bool slice_equals(const std::vector<double>& values, std::int64_t first, std::int64_t end,
                  const std::vector<double>& expected) {
    const auto size = static_cast<std::int64_t>(values.size());
    first = std::min(std::max(first, std::int64_t{0}), size);
    end = std::min(std::max(end, first), size);
    return std::equal(values.begin() + first, values.begin() + end, expected.begin(), expected.end(),
                      [](double a, double b) { return a == b; });
}

// The setup of a plan's vertical schedule: the route's start, threshold, the plan's jumps and sneaks, and the
// profile's and plan's vertical contacts merged.
VerticalSetup schedule_setup(const Route& route, const Profile& profile, const Plan& plan) {
    std::vector<VerticalContact> contacts = profile.contacts;
    if (plan.vertical_contacts)
        contacts.insert(contacts.end(), plan.vertical_contacts->begin(), plan.vertical_contacts->end());
    VerticalSetup vertical;
    vertical.profile = "minecraft-1.8.9";
    vertical.position = route.initial.position[1];
    vertical.velocity = route.initial.velocity[1];
    vertical.threshold = route.physics_threshold.value_or(.005);
    for (bool j : plan.jump) vertical.jump_velocity.push_back(j ? std::optional<double>(kJumpVelocity) : std::nullopt);
    vertical.sneak = plan.sneak.value_or(std::vector<bool>(static_cast<std::size_t>(plan.ticks), false));
    vertical.contacts = merge_vertical_contacts(contacts);
    return vertical;
}

// The ground flag at every state the plan schedules: its grounded inputs, then the profile's last state.
std::vector<bool> scheduled_ground(const Profile& profile, const Plan& plan) {
    std::vector<bool> grounded = plan.grounded;
    grounded.push_back(profile.grounded.back());
    return grounded;
}

}  // namespace

VerticalCheck scheduled_vertical(const Route& route, const Profile& profile, const Plan& plan) {
    return VerticalCheck{true, schedule_setup(route, profile, plan), profile.position, profile.velocity,
                         scheduled_ground(profile, plan)};
}

VerticalCheck validate_vertical_schedule(const Route& route, const Profile& profile, const Plan& plan) {
    const std::int64_t n = plan.ticks;
    VerticalSetup vertical = schedule_setup(route, profile, plan);
    std::set<std::int64_t> hit_states;
    for (const HorizontalContact& c : plan.contacts) hit_states.insert(c.state);
    const auto ticks = static_cast<std::size_t>(n);
    Problem problem;
    problem.ticks = n;
    problem.position = problem.velocity = {0., 0.};
    problem.magnitude = std::vector<double>(ticks, .1);
    problem.friction = problem.base = problem.yaw = std::vector<double>(ticks, 0.);
    double x = 0.;
    for (std::int64_t t = 0; t < n; ++t) {
        const bool hit = hit_states.count(t + 1);
        x += hit ? .05 : .1;
        if (hit) problem.contacts.push_back({t + 1, 0, x, 1.});
    }
    problem.ladder_ticks = plan.ladder_ticks.value_or(std::vector<bool>(ticks + 1, false));
    problem.objective = {Axis::x, ObjectiveSense::maximize, std::nullopt, n, NumericalObjectiveKind::position, {}};
    problem.vertical = vertical;
    Candidate checked = validate(problem, problem.yaw);
    // The movement program fixes its own terminal ground and its whole vertical trace.
    std::vector<double> y = checked.y.value(), vy = checked.vy.value();
    std::vector<bool> on_ground = checked.on_ground.value();
    const bool matched =
        slice_equals(y, 0, n + 1, profile.position) && slice_equals(vy, 0, n + 1, profile.velocity);
    const bool feasible = matched && checked.feasible && on_ground == scheduled_ground(profile, plan);
    return VerticalCheck{feasible, std::move(vertical), std::move(y), std::move(vy), std::move(on_ground)};
}

Value to_value(const VerticalCheck& check) { return codec::encode(check); }

VerticalSetup with_reference(const VerticalCheck& check) {
    VerticalSetup setup = check.vertical;
    setup.reference_position = check.y;
    setup.reference_velocity = check.vy;
    return setup;
}

}  // namespace pkc
