// Scalar replay of a fixed continuous request.
#include "pkc/validation/numerical.hpp"
#include "numerical_internal.hpp"

#include <array>
#include <map>
#include <string>
#include <vector>

#include "../angles.hpp"
#include "../codec.hpp"
#include "candidate_records.hpp"
#include "../schema.hpp"
#include "pkc/vertical.hpp"


namespace pkc {
namespace {

using Pair = std::array<double, 2>;


void finite(double value, const std::string& name) {
    if (!std::isfinite(value)) fail(name + " must be a finite number");
}

}  // namespace

double objective_score(const NumericalObjective& objective, const std::vector<Pair>& positions,
                       const std::vector<Pair>& velocities) {
    const auto tick = static_cast<std::size_t>(objective.tick);
    if (!objective.custom_yaw) return positions[tick][objective.axis == Axis::x ? 0 : 1];
    const double angle = radians(*objective.custom_yaw);
    Pair point = positions[tick];
    if (objective.type == NumericalObjectiveKind::motion && tick > 0)
        point = {point[0] - positions[tick - 1][0], point[1] - positions[tick - 1][1]};
    if (objective.type == NumericalObjectiveKind::coast)
        point = {point[0] + *objective.coast * velocities[tick][0], point[1] + *objective.coast * velocities[tick][1]};
    return -std::sin(angle) * point[0] + std::cos(angle) * point[1];
}

double wrap(double value) {  // into (-180, 180]
    value = std::fmod(value, 360);
    if (value > 180) value -= 360;
    if (value <= -180) value += 360;
    return value;
}

namespace {

std::int64_t cap_branch(double value) { return value < -kCap ? -1 : value > kCap ? 1 : 0; }  // the clamp branch: -1, 0 or 1

// The wall's left side minus its rhs at the replayed positions and facings (wrapped for a facing wall).
double wall_residual(const ConstraintRow& wall, const std::vector<Pair>& positions, const std::vector<double>& yaw) {
    const ConstraintMode mode = wall.mode;
    const std::int64_t t1 = *wall.t1;
    const std::optional<std::int64_t>& t2 = wall.t2;
    auto sign = [&] { return static_cast<double>(wall.op == RowOperation::plus ? 1 : -1); };
    double lhs{};
    if (mode == ConstraintMode::x || mode == ConstraintMode::z) {
        const int axis = mode == ConstraintMode::x ? 0 : 1;
        lhs = positions[t1][axis];
        if (t2) lhs = lhs + sign() * positions[*t2][axis];
    } else if (mode == ConstraintMode::facing) {
        lhs = yaw[t1];
        if (t2) lhs = lhs + sign() * yaw[*t2];
    } else {
        const Pair &a = positions[t1], &b = positions[t2.value()];
        const double dx = std::fabs(a[0] - b[0]), dz = std::fabs(a[1] - b[1]);
        lhs = mode == ConstraintMode::dxz ? dx - dz : dz - dx;
    }
    const double residual = lhs - wall.rhs;
    return mode == ConstraintMode::facing ? wrap(residual) : residual;
}

// Single recurrence, contact, wall and vertical check; controls[t] is tick t's acceleration.
Candidate replay(const Problem& problem, const std::vector<double>& yaw, const std::vector<Pair>& controls) {
    const std::int64_t n = problem.ticks;
    std::vector<Pair> positions{problem.position}, velocities{problem.velocity};
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> contacts;
    for (const auto& c : problem.contacts) contacts[{c.state, c.axis}] = &c;
    const double threshold = problem.threshold;
    const std::vector<double>& friction = problem.friction;
    std::vector<ContactMiss> missed;
    std::vector<WrongSideContact> wrong_side;
    std::vector<PatternMismatch> mismatches;
    std::vector<Branches> caps;
    std::vector<CapMismatch> cap_mismatches;
    std::vector<MovementMismatch> movement_mismatches;
    std::vector<VerticalFailure> vertical_failures;
    const std::vector<bool> ladder = problem.ladder_ticks.value_or(std::vector<bool>(n + 1, false));
    const std::optional<VerticalSetup>& vertical = problem.vertical;
    const std::optional<CompiledMovement>& movement = problem.movement;
    const std::optional<std::vector<Branches>>& inertia = problem.inertia_pattern;
    const std::optional<std::vector<Branches>>& ladder_pattern = problem.ladder_pattern;
    std::vector<bool> previous_hits{vertical   ? vertical->previous_horizontal_collision
                                    : movement ? movement->horizontal_collision[0]
                                               : false};
    std::vector<double> y, vy;
    std::vector<bool> grounded;
    std::vector<VerticalContactRow> rows;
    std::vector<std::optional<double>> jumps;
    std::vector<bool> sneak;
    double vertical_threshold{};
    if (vertical) {
        y.push_back(vertical->position);
        vy.push_back(vertical->velocity);
        grounded.push_back(vertical->on_ground);
        rows = vertical_rows(vertical->contacts);
        for (const auto& j : vertical->jump_velocity) jumps.push_back(j);
        sneak = vertical->sneak;
        vertical_threshold = vertical->threshold;
    }
    for (std::int64_t t = 0; t < n; ++t) {
        Pair move{}, next_velocity{};
        Branches tick_caps{};
        bool hit = false;
        for (std::int64_t axis = 0; axis < 2; ++axis) {
            const double incoming = velocities[t][axis];
            const bool zero = std::fabs(incoming) < threshold;
            if (inertia) {
                const std::int64_t branch = (*inertia)[t][axis];
                if ((branch == 0 && !zero) ||
                    ((branch == -1 || branch == 1) && (static_cast<double>(branch) * incoming) < threshold))
                    mismatches.push_back({t, axis, incoming, branch});
            }
            double displacement = (zero ? 0. : incoming) + controls[t][axis];
            tick_caps[axis] = ladder[t] ? cap_branch(displacement) : 0;
            if (ladder_pattern && ladder[t]) {
                const std::int64_t b = (*ladder_pattern)[t][axis];
                const double d = displacement;
                const bool valid = b == -1  ? d <= -kCap + kReplayTolerance
                                   : b == 1 ? d >= kCap - kReplayTolerance
                                            : -kCap - kReplayTolerance <= d && d <= kCap + kReplayTolerance;
                if (!valid)
                    cap_mismatches.push_back({t, axis, displacement, b});
            }
            if (ladder[t]) displacement = std::max(-kCap, std::min(kCap, displacement));  // clamp
            double proposed = positions[t][axis] + displacement;
            double carry = friction[t] * displacement;
            if (auto found = contacts.find({t + 1, axis}); found != contacts.end()) {
                const double direction = found->second->direction, plane = found->second->plane;
                const double approach = direction * (positions[t][axis] - plane);
                const double reach = direction * (proposed - plane);
                if (approach > kReplayTolerance)
                    wrong_side.push_back({t + 1, axis, approach});
                if (reach < 0)
                    missed.push_back({t + 1, axis, -reach});
                if (approach <= kReplayTolerance && reach >= 0) {
                    hit |= reach > 0;
                    proposed = plane;
                    carry = 0.0;
                }
            }
            finite(proposed, "replayed position");
            finite(carry, "replayed velocity");
            move[axis] = proposed;
            next_velocity[axis] = carry;
        }
        positions.push_back(move);
        velocities.push_back(next_velocity);
        caps.push_back(tick_caps);
        previous_hits.push_back(hit);
        if (movement && hit != movement->horizontal_collision[t + 1])
            movement_mismatches.push_back({t + 1, MovementMismatchReason::horizontal_collision_schedule});
        if (vertical) {
            StepResult step = vertical_step(rows, jumps, sneak, vertical_threshold, t, y[t], vy[t], ladder[t],
                                            grounded[t], kReplayTolerance, &vertical_failures);
            y.push_back(step.proposed);
            vy.push_back(vertical_carry(step.carry, ladder[t + 1], previous_hits[t + 1]));
            grounded.push_back(step.ground);
            if (movement && grounded[t] != movement->ground[t])
                movement_mismatches.push_back({t, MovementMismatchReason::ground_schedule});
        }
    }
    double worst = 0.0;
    std::optional<std::string> worst_name;
    if (vertical) {
        for (const auto& [expected, values, label] : {std::tuple{&vertical->reference_position, &y, "Y"},
                                                       std::tuple{&vertical->reference_velocity, &vy, "VY"}}) {
            if (!*expected) continue;
            for (std::size_t state = 0; state < (*expected)->size(); ++state) {
                double violation = std::fabs((*values)[state] - (**expected)[state]);
                if (violation > worst) {
                    worst = violation;
                    worst_name = std::string(label) + "@" + std::to_string(state);
                }
            }
        }
    }
    for (const ConstraintRow& wall : problem.walls) {
        const ConstraintMode mode = wall.mode;
        const std::int64_t t1 = *wall.t1;
        const double residual = wall_residual(wall, positions, yaw);
        finite(residual, "constraint residual");
        const Comparison cmp = wall.cmp;
        const double violation = cmp == Comparison::equal ? std::fabs(residual)
            : std::max(0.0, cmp == Comparison::less_equal ? residual : -residual);
        if (violation > worst) {
            worst = violation;
            worst_name = wall.name.value_or(as_text(codec::encode(mode)) + "@" + std::to_string(t1));
        }
    }
    const double score = objective_score(problem.objective, positions, velocities);
    finite(score, "objective");
    const bool feasible = worst <= kReplayTolerance && missed.empty() && wrong_side.empty() && mismatches.empty() &&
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

Candidate validate(const Problem& problem, const std::vector<double>& yaw) {
    const std::int64_t n = problem.ticks;
    if (static_cast<std::int64_t>(yaw.size()) != n) fail("Wrong returned facing count");
    const std::vector<double> &base = problem.base, &magnitude = problem.magnitude;
    std::vector<Pair> controls;
    for (std::int64_t t = 0; t < n; ++t) {
        const double angle = base[t] + radians(yaw[t]);
        controls.push_back({magnitude[t] * std::cos(angle), magnitude[t] * std::sin(angle)});
    }
    return replay(problem, yaw, controls);
}

Candidate validate_controls(const Problem& problem, const std::vector<Pair>& controls) {
    const auto ticks = static_cast<std::size_t>(problem.ticks);
    if (controls.size() != ticks) fail("Wrong returned control count");
    const std::vector<double> &base = problem.base, &magnitude = problem.magnitude;
    std::vector<double> yaw;
    for (std::size_t t = 0; t < ticks; ++t)
        yaw.push_back(wrap(degrees(std::atan2(controls[t][1], controls[t][0]) - base[t])));
    Candidate result = replay(problem, yaw, controls);
    // Full-magnitude controls exceed the disk by rounding; only a real excess fails.
    std::size_t worst = 0;
    std::vector<double> excess;
    for (std::size_t t = 0; t < ticks; ++t) {
        excess.push_back(std::hypot(controls[t][0], controls[t][1]) - magnitude[t]);
        if (excess[t] > excess[worst]) worst = t;
    }
    if (excess[worst] > kReplayTolerance) {
        result.feasible = false;
        if (excess[worst] > result.violation) {
            result.violation = excess[worst];
            result.worst_constraint = "acceleration_disk@" + std::to_string(worst);
        }
    }
    result.controls = controls;
    return result;
}

std::vector<std::array<double, 2>> raw_movement(const Problem& problem, const Candidate& candidate) {
    std::vector<std::array<double, 2>> raw;
    if (candidate.controls) {
        const auto& controls = *candidate.controls;
        for (std::size_t t = 0; t < std::min(candidate.velocity.size(), controls.size()); ++t)
            raw.push_back(
                {candidate.velocity[t][0] + controls[t][0], candidate.velocity[t][1] + controls[t][1]});
        return raw;
    }
    const double threshold = problem.threshold;
    for (std::size_t t = 0; t < candidate.yaw.size(); ++t) {
        const double angle = problem.base[t] + radians(candidate.yaw[t]);
        const double q[2] = {std::cos(angle), std::sin(angle)};
        std::array<double, 2> row{};
        for (std::size_t a = 0; a < 2; ++a) {
            double v = candidate.velocity[t][a];
            const double kept = std::fabs(v) >= threshold ? v : 0.;
            row[a] = kept + problem.magnitude[t] * q[a];
        }
        raw.push_back(row);
    }
    return raw;
}

std::vector<double> wall_slacks(const Problem& problem, const std::vector<Pair>& positions,
                                const std::vector<double>& yaw) {
    std::vector<double> out;
    for (const ConstraintRow& wall : problem.walls) {
        const double residual = wall_residual(wall, positions, yaw);
        out.push_back(wall.cmp == Comparison::equal               ? -std::fabs(residual)
                      : wall.cmp == Comparison::greater_equal ? residual
                                                              : -residual);
    }
    return out;
}

Value to_value(const Candidate& candidate) { return codec::encode(candidate); }
Candidate candidate_from_value(const Value& value) { return codec::from_value<Candidate>(value, "candidate"); }

}  // namespace pkc
