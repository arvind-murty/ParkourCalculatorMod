// Scalar replay of a fixed continuous request. Positions, velocities and residuals are Num, so a request's integer
// start or contact plane stays an integer.
#include "pkc/validation/numerical.hpp"
#include "numerical_internal.hpp"

#include <array>
#include <map>
#include <string>
#include <vector>

#include "../angles.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "pkc/vertical.hpp"

namespace pkc::codec {

PKC_RECORD(ReplayResume);
PKC_RECORD(Candidate);

template <class R, class V>
void describe(R& r, V& v, ReplayResume*) {
    v.req("y", r.y);
    v.req("vy", r.vy);
    v.req("onGround", r.on_ground);
    v.req("previousHorizontalCollision", r.previous_horizontal_collision);
}

template <class R, class V>
void describe(R& c, V& v, Candidate*) {
    v.req("feasible", c.feasible);
    v.req("violation", c.violation);
    v.req("worstConstraint", c.worst_constraint);
    v.req("objective", c.objective);
    v.req("missedContacts", c.missed_contacts);
    v.req("wrongSideContacts", c.wrong_side_contacts);
    v.req("patternMismatches", c.pattern_mismatches);
    v.req("yaw", c.yaw);
    v.req("positions", c.positions);
    v.req("velocity", c.velocity);
    v.opt("movementMismatches", c.movement_mismatches);
    v.opt("horizontalCollision", c.horizontal_collision);
    v.opt("ladderPattern", c.ladder_pattern);
    v.opt("ladderPatternMismatches", c.ladder_pattern_mismatches);
    v.opt("y", c.y);
    v.opt("vy", c.vy);
    v.opt("onGround", c.on_ground);
    v.opt("verticalFailures", c.vertical_failures);
    v.opt("resume", c.resume);
    v.opt("controls", c.controls);
    v.opt("model", c.model);
    v.opt("rawMovement", c.raw_movement);
    v.opt("movement", c.movement);
    v.opt("friction", c.friction);
}

}  // namespace pkc::codec

namespace pkc {
namespace {

using Pair = std::array<Num, 2>;

Num neg(const Num& a) { return {-a.value, a.integral}; }
Num num_abs(const Num& a) { return {std::fabs(a.value), a.integral}; }

void finite(const Num& value, const std::string& name) {
    if (!std::isfinite(value.value)) fail(name + " must be a finite number");
}

}  // namespace

double wrap(double value) {  // into (-180, 180]
    value = std::fmod(value, 360);
    if (value > 180) value -= 360;
    if (value <= -180) value += 360;
    return value;
}

namespace {

std::int64_t cap_branch(double value) { return value < -kCap ? -1 : value > kCap ? 1 : 0; }  // the clamp branch: -1, 0 or 1

// _replay: the one recurrence/contact/wall/vertical check; controls[t] is tick t's acceleration.
Candidate replay(const Problem& problem, const std::vector<Num>& yaw, const std::vector<Pair>& controls) {
    const std::int64_t n = problem.ticks;
    std::vector<Pair> positions{problem.position}, velocities{problem.velocity};
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> contacts;
    for (const auto& c : problem.contacts) contacts[{c.state, c.axis}] = &c;
    const Num threshold = problem.threshold;
    const std::vector<Num>& friction = problem.friction;
    Array missed, wrong_side, mismatches, caps, cap_mismatches, movement_mismatches, vertical_failures;
    const std::vector<bool> ladder = problem.ladder_ticks.value_or(std::vector<bool>(n + 1, false));
    const std::optional<VerticalSetup>& vertical = problem.vertical;
    const std::optional<CompiledMovement>& movement = problem.movement;
    const std::optional<std::vector<Branches>>& inertia = problem.inertia_pattern;
    const std::optional<std::vector<Branches>>& ladder_pattern = problem.ladder_pattern;
    std::vector<bool> previous_hits{vertical   ? vertical->previous_horizontal_collision
                                    : movement ? movement->horizontal_collision[0]
                                               : false};
    std::vector<Num> y, vy;
    std::vector<bool> grounded;
    std::vector<VerticalContactRow> rows;
    std::vector<std::optional<Num>> jumps;
    std::vector<bool> sneak;
    Num vertical_threshold;
    if (vertical) {
        y.push_back(vertical->position);
        vy.push_back(vertical->velocity);
        grounded.push_back(vertical->on_ground);
        rows = vertical_rows(vertical->contacts);
        for (const auto& j : vertical->jump_velocity) jumps.push_back(j.value);
        sneak = vertical->sneak;
        vertical_threshold = vertical->threshold;
    }
    for (std::int64_t t = 0; t < n; ++t) {
        Pair move, next_velocity;
        Array tick_caps;
        bool hit = false;
        for (std::int64_t axis = 0; axis < 2; ++axis) {
            const Num incoming = velocities[t][axis];
            const bool zero = std::fabs(incoming.value) < threshold.value;
            if (inertia) {
                const std::int64_t branch = (*inertia)[t][axis];
                if ((branch == 0 && !zero) ||
                    ((branch == -1 || branch == 1) && mul(whole(branch), incoming).value < threshold.value))
                    mismatches.push_back(object({{"tick", integer_value(t)}, {"axis", integer_value(axis)},
                                                 {"incoming", value(incoming)}, {"branch", integer_value(branch)}}));
            }
            Num displacement = add(zero ? whole(0) : incoming, controls[t][axis]);
            tick_caps.push_back(integer_value(ladder[t] ? cap_branch(displacement.value) : 0));
            if (ladder_pattern && ladder[t]) {
                const std::int64_t b = (*ladder_pattern)[t][axis];
                const double d = displacement.value;
                const bool valid = b == -1  ? d <= -kCap + kReplayTolerance
                                   : b == 1 ? d >= kCap - kReplayTolerance
                                            : -kCap - kReplayTolerance <= d && d <= kCap + kReplayTolerance;
                if (!valid)
                    cap_mismatches.push_back(object({{"tick", integer_value(t)}, {"axis", integer_value(axis)},
                                                     {"raw", value(displacement)}, {"branch", integer_value(b)}}));
            }
            if (ladder[t]) displacement = num_max(flt(-kCap), num_min(flt(kCap), displacement));  // clamp
            Num proposed = add(positions[t][axis], displacement);
            Num carry = mul(friction[t], displacement);
            if (auto found = contacts.find({t + 1, axis}); found != contacts.end()) {
                const Num direction = found->second->direction, plane = found->second->plane;
                const Num approach = mul(direction, sub(positions[t][axis], plane));
                const Num reach = mul(direction, sub(proposed, plane));
                if (approach.value > kReplayTolerance)
                    wrong_side.push_back(object({{"state", integer_value(t + 1)}, {"axis", integer_value(axis)},
                                                 {"violation", value(approach)}}));
                if (reach.value < 0)
                    missed.push_back(object({{"state", integer_value(t + 1)}, {"axis", integer_value(axis)},
                                             {"shortBy", value(neg(reach))}}));
                if (approach.value <= kReplayTolerance && reach.value >= 0) {
                    hit |= reach.value > 0;
                    proposed = plane;
                    carry = flt(0.0);
                }
            }
            finite(proposed, "replayed position");
            finite(carry, "replayed velocity");
            move[axis] = proposed;
            next_velocity[axis] = carry;
        }
        positions.push_back(move);
        velocities.push_back(next_velocity);
        caps.push_back(array(std::move(tick_caps)));
        previous_hits.push_back(hit);
        if (movement && hit != movement->horizontal_collision[t + 1])
            movement_mismatches.push_back(
                object({{"state", integer_value(t + 1)}, {"reason", text("horizontal_collision_schedule")}}));
        if (vertical) {
            StepResult step = vertical_step(rows, jumps, sneak, vertical_threshold, t, y[t], vy[t], ladder[t],
                                            grounded[t], kReplayTolerance, &vertical_failures);
            y.push_back(step.proposed);
            vy.push_back(vertical_carry(step.carry, ladder[t + 1], previous_hits[t + 1]));
            grounded.push_back(step.ground);
            if (movement && grounded[t] != movement->ground[t])
                movement_mismatches.push_back(object({{"state", integer_value(t)}, {"reason", text("ground_schedule")}}));
        }
    }
    Num worst = flt(0.0);
    Value worst_name{nullptr};
    if (vertical) {
        for (const auto& [expected, values, label] : {std::tuple{&vertical->reference_position, &y, "Y"},
                                                       std::tuple{&vertical->reference_velocity, &vy, "VY"}}) {
            if (!*expected) continue;
            for (std::size_t state = 0; state < (*expected)->size(); ++state) {
                Num violation = num_abs(sub((*values)[state], (**expected)[state]));
                if (violation.value > worst.value) {
                    worst = violation;
                    worst_name = text(std::string(label) + "@" + std::to_string(state));
                }
            }
        }
    }
    for (const ConstraintRow& wall : problem.walls) {
        const std::string& mode = wall.mode;
        const std::int64_t t1 = *wall.t1;
        const std::optional<std::int64_t>& t2 = wall.t2;
        auto sign = [&] { return whole(wall.op == "PLUS" ? 1 : -1); };
        Num lhs;
        if (mode == "X" || mode == "Z") {
            const int axis = mode == "X" ? 0 : 1;
            lhs = positions[t1][axis];
            if (t2) lhs = add(lhs, mul(sign(), positions[*t2][axis]));
        } else if (mode == "F") {
            lhs = yaw[t1];
            if (t2) lhs = add(lhs, mul(sign(), yaw[*t2]));
        } else {
            const Pair &a = positions[t1], &b = positions[t2.value()];
            const Num dx = num_abs(sub(a[0], b[0])), dz = num_abs(sub(a[1], b[1]));
            lhs = mode == "DXZ" ? sub(dx, dz) : sub(dz, dx);
        }
        Num residual = sub(lhs, wall.rhs);
        if (mode == "F") residual = flt(wrap(residual.value));
        finite(residual, "constraint residual");
        const std::string& cmp = wall.cmp;
        const Num violation = cmp == "EQ" ? num_abs(residual) : num_max(flt(0.0), cmp == "LE" ? residual : neg(residual));
        if (violation.value > worst.value) {
            worst = violation;
            worst_name = text(wall.name.value_or(mode + "@" + std::to_string(t1)));
        }
    }
    const NumericalObjective& objective = problem.objective;
    const std::int64_t tick = objective.tick;
    Num score;
    if (!objective.custom_yaw) {
        score = positions[tick][objective.axis == "X" ? 0 : 1];
    } else {
        const double angle = radians(objective.custom_yaw->value);
        Pair point = positions[tick];
        if (objective.type == "MOTION" && tick > 0)
            point = {sub(point[0], positions[tick - 1][0]), sub(point[1], positions[tick - 1][1])};
        score = flt(-std::sin(angle) * point[0].value + std::cos(angle) * point[1].value);
    }
    finite(score, "objective");
    const bool feasible = worst.value <= kReplayTolerance && missed.empty() && wrong_side.empty() && mismatches.empty() &&
                          cap_mismatches.empty() && vertical_failures.empty() && movement_mismatches.empty();
    Candidate result;
    result.feasible = feasible;
    result.violation = worst;
    result.worst_constraint = worst_name;
    result.objective = score;
    result.missed_contacts = std::move(missed);
    result.wrong_side_contacts = std::move(wrong_side);
    result.pattern_mismatches = std::move(mismatches);
    result.yaw = yaw;
    result.positions = std::move(positions);
    result.velocity = std::move(velocities);
    if (movement) {
        result.movement_mismatches = std::move(movement_mismatches);
        result.horizontal_collision = previous_hits;
    }
    if (problem.ladder_ticks) {
        result.ladder_pattern = std::move(caps);
        result.ladder_pattern_mismatches = std::move(cap_mismatches);
        result.horizontal_collision = previous_hits;
    }
    if (vertical) {
        result.y = y;
        result.vy = vy;
        result.on_ground = grounded;
        result.horizontal_collision = previous_hits;
        result.vertical_failures = std::move(vertical_failures);
        result.resume = ReplayResume{y.back(), vy.back(), grounded.back(), previous_hits.back()};
    }
    return result;
}

}  // namespace

Candidate validate(const Problem& problem, const Value& yaw_value) {
    const std::int64_t n = problem.ticks;
    if (!is_list(yaw_value) || static_cast<std::int64_t>(items(yaw_value).size()) != n)
        fail("Wrong returned facing count");
    std::vector<Num> yaw;
    for (const auto& v : items(yaw_value)) yaw.push_back(number(v, "returned facing"));
    const std::vector<Num> &base = problem.base, &magnitude = problem.magnitude;
    std::vector<Pair> controls;
    for (std::int64_t t = 0; t < n; ++t) {
        const double angle = base[t].value + radians(yaw[t].value);
        controls.push_back({flt(magnitude[t].value * std::cos(angle)), flt(magnitude[t].value * std::sin(angle))});
    }
    return replay(problem, yaw, controls);
}

Candidate validate_controls(const Problem& problem, const Value& controls_value) {
    const std::int64_t n = problem.ticks;
    const auto ticks = static_cast<std::size_t>(n);
    if (!is_list(controls_value) || items(controls_value).size() != ticks ||
        std::any_of(items(controls_value).begin(), items(controls_value).end(),
                    [](const Value& c) { return !is_list(c) || items(c).size() != 2; }))
        fail("Wrong returned control count");
    std::vector<Pair> controls;
    for (const auto& c : items(controls_value))
        controls.push_back({number(items(c)[0], "returned control"), number(items(c)[1], "returned control")});
    const std::vector<Num> &base = problem.base, &magnitude = problem.magnitude;
    std::vector<Num> yaw;
    for (std::size_t t = 0; t < ticks; ++t)
        yaw.push_back(flt(wrap(degrees(std::atan2(controls[t][1].value, controls[t][0].value) - base[t].value))));
    Candidate result = replay(problem, yaw, controls);
    // Full-magnitude controls exceed the disk by rounding; only a real excess fails.
    std::size_t worst = 0;
    std::vector<double> excess;
    for (std::size_t t = 0; t < ticks; ++t) {
        excess.push_back(std::hypot(controls[t][0].value, controls[t][1].value) - magnitude[t].value);
        if (excess[t] > excess[worst]) worst = t;
    }
    if (excess[worst] > kReplayTolerance) {
        result.feasible = false;
        if (excess[worst] > result.violation.value) {
            result.violation = flt(excess[worst]);
            result.worst_constraint = text("acceleration_disk@" + std::to_string(worst));
        }
    }
    result.controls = controls;
    return result;
}

std::vector<std::array<Num, 2>> raw_movement(const Problem& problem, const Candidate& candidate) {
    std::vector<std::array<Num, 2>> raw;
    if (candidate.controls) {
        const auto& controls = *candidate.controls;
        for (std::size_t t = 0; t < std::min(candidate.velocity.size(), controls.size()); ++t)
            raw.push_back(
                {add(candidate.velocity[t][0], controls[t][0]), add(candidate.velocity[t][1], controls[t][1])});
        return raw;
    }
    const double threshold = problem.threshold.value;
    for (std::size_t t = 0; t < candidate.yaw.size(); ++t) {
        const double angle = problem.base[t].value + radians(candidate.yaw[t].value);
        const double q[2] = {std::cos(angle), std::sin(angle)};
        std::array<Num, 2> row;
        for (std::size_t a = 0; a < 2; ++a) {
            const Num& v = candidate.velocity[t][a];
            const Num kept = std::fabs(v.value) >= threshold ? v : whole(0);
            row[a] = add(kept, mul(problem.magnitude[t], flt(q[a])));
        }
        raw.push_back(row);
    }
    return raw;
}

Value to_value(const Candidate& candidate) { return codec::encode(candidate); }
Candidate candidate_from_value(const Value& value) { return codec::from_value<Candidate>(value, "candidate"); }

}  // namespace pkc
