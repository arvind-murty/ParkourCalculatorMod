// Vertical physics and vertical profiles.
#include "pkc/vertical.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <type_traits>

#include "schema.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

bool same(const std::optional<double>& a, const std::optional<double>& b) {
    return a.has_value() == b.has_value() && (!a || *a == *b);
}

}  // namespace

std::vector<VerticalContact> merge_vertical_contacts(const std::vector<VerticalContact>& contacts) {
    std::map<std::int64_t, const VerticalContact*> merged;
    for (const auto& contact : contacts) {
        auto [found, inserted] = merged.try_emplace(contact.state, &contact);
        if (inserted) continue;
        const VerticalContact& previous = *found->second;
        if (previous.plane != contact.plane || previous.direction != contact.direction ||
            previous.movement_case != contact.movement_case || previous.step != contact.step ||
            !same(previous.lower_height, contact.lower_height) ||
            !same(previous.higher_height, contact.higher_height) || !same(previous.clearance, contact.clearance))
            fail("Conflicting contacts on one input axis");
    }
    std::vector<VerticalContact> result;
    result.reserve(merged.size());
    for (const auto& [state, contact] : merged) result.push_back(*contact);
    return result;
}

double vertical_move(double threshold, const std::optional<double>& jump, bool sneak, double velocity,
                  bool on_ladder) {
    double movement = std::fabs(velocity) < threshold ? 0. : velocity;
    if (jump) movement = *jump;
    if (on_ladder) {
        movement = std::max(movement, -0.15);
        if (sneak && movement < 0) movement = 0.;
    }
    return movement;
}

double vertical_move(const VerticalTrace& config, std::int64_t tick, double velocity, bool on_ladder) {
    const auto t = static_cast<std::size_t>(tick);
    return vertical_move(config.threshold, config.jump_velocity.at(t), config.sneak.at(t), velocity, on_ladder);
}

StepResult vertical_step(const std::vector<VerticalContactRow>& contacts,
                         const std::vector<std::optional<double>>& jumps, const std::vector<bool>& sneak,
                         double threshold, std::int64_t tick, double position, double velocity, bool on_ladder,
                         bool grounded, double tolerance, std::vector<VerticalFailure>* failures) {
    auto failure = [&](std::int64_t state, VerticalFailureReason reason,
                       std::optional<MovementCase> movement_case = std::nullopt,
                       std::optional<double> short_by = std::nullopt) {
        if (failures) failures->push_back({state, reason, movement_case, short_by});
    };
    double movement = std::abs(velocity) < threshold ? 0.0 : velocity;
    bool jumping = jumps[tick].has_value();
    if (jumping) movement = *jumps[tick];
    if (on_ladder) {
        if (-0.15 > movement) movement = -0.15;
        if (sneak[tick] && movement < 0) movement = 0.0;
    }
    double proposed = position + movement, carry = movement;
    bool ground = false, failed = jumping && !grounded;
    if (failed) failure(tick, VerticalFailureReason::jump_requires_ground);
    for (const auto& contact : contacts) {
        if (contact.state != tick + 1) continue;
        double plane = contact.plane;
        if (contact.movement_case) {
            const MovementCase kind = *contact.movement_case;
            double delta = plane - position;
            double lower = contact.lower_height ? *contact.lower_height : position;
            double upper = contact.higher_height ? *contact.higher_height : plane;
            double m = movement, y = position;
            bool valid = false;
            if (kind == MovementCase::normal_step) {
                // No rise from over neither face: the Y phase drops the feet below the top, so its side is met.
                valid = grounded && !jumping && 0 <= delta && delta <= kStepHeight + tolerance;
            } else if (kind == MovementCase::step_over) {
                // Onto a top the tick would drop the feet past: its side is met, and the step ends where it rose from.
                valid = grounded && !jumping && plane == y && proposed < upper && upper < y;
            } else if (kind == MovementCase::slab_boost) {
                valid = grounded && jumping && m < delta && delta <= kStepHeight + tolerance;
            } else if (kind == MovementCase::blip || kind == MovementCase::blip_up ||
                       kind == MovementCase::corner_blip || kind == MovementCase::corner_blip_up) {
                valid = !grounded && m < 0 && y >= lower && proposed < lower;
                if (kind == MovementCase::blip) {
                    valid = valid && 0 <= delta && delta <= kStepHeight + tolerance;
                } else {
                    valid = valid && plane == y;
                    double gap = upper - y;
                    const bool up = kind == MovementCase::blip_up || kind == MovementCase::corner_blip_up;
                    valid = valid && (up ? y > upper : 0 <= gap && gap <= kStepHeight + tolerance);
                }
            } else if (kind == MovementCase::corner_jump_cancel) {
                double gap = upper - y;
                valid = grounded && jumping && kJumpVelocity < gap && gap <= kStepHeight + tolerance &&
                        plane == y;
            } else if (kind == MovementCase::grind) {
                double clearance = contact.clearance ? *contact.clearance : -1;
                valid = grounded && jumping && 0 <= clearance && clearance < m && plane == y;
            }
            if (valid) {
                proposed = plane;
                carry = 0.0;
                ground = kind == MovementCase::normal_step || kind == MovementCase::step_over ||
                         kind == MovementCase::blip ||
                         kind == MovementCase::blip_up || kind == MovementCase::corner_blip ||
                         kind == MovementCase::corner_blip_up;
            } else {
                failed = true;
                failure(tick + 1, VerticalFailureReason::invalid_movement_case, kind);
            }
        } else if (contact.step) {
            double rise = plane - position;
            bool valid = (grounded || movement < 0) && movement < rise && 0 < rise &&
                         rise <= kStepHeight + tolerance;
            if (valid) {
                proposed = plane;
                carry = 0.0;
                ground = movement < 0;
            } else {
                failed = true;
                failure(tick + 1, VerticalFailureReason::invalid_step);
            }
        } else {
            double direction = static_cast<double>(contact.direction);
            double approach = direction * (position - plane);
            double reach = direction * (proposed - plane);
            if (approach > tolerance || reach < 0) {
                failed = true;
                double short_by = std::max(std::max(approach, {-reach}), 0.0);
                failure(tick + 1, VerticalFailureReason::missed_vertical_contact, std::nullopt, short_by);
            } else {
                proposed = plane;
                carry = 0.0;
                ground = contact.direction < 0 && movement < 0;
            }
        }
    }
    if (!std::isfinite(proposed) || !std::isfinite(carry)) fail("Non-finite vertical replay");
    return {proposed, carry, ground, failed};
}

double vertical_carry(double movement, bool on_ladder, bool previous_horizontal_collision) {
    if (on_ladder && previous_horizontal_collision) return kClimbCarry;
    return (movement - kGravity) * kYDrag;
}

Trace trace_ladder_schedule(const ScalarState& initial, const std::vector<bool>& ladder,
                            const std::vector<bool>& sneak, const std::vector<bool>& hit,
                            const std::vector<std::optional<double>>& jump,
                            const std::vector<VerticalContact>& contacts, double threshold,
                            const TraceOptions& options) {
    const auto n = static_cast<std::int64_t>(hit.size());
    if (n < 1) fail("ticks is out of range");
    if (static_cast<std::int64_t>(ladder.size()) != n + 1) fail("ladder has the wrong length");
    if (static_cast<std::int64_t>(sneak.size()) != n) fail("Sneak has the wrong length");
    if (static_cast<std::int64_t>(jump.size()) != n) fail("Jump impulses have the wrong length");
    if (options.min_landing_state < 0 || options.min_landing_state > n)
        fail("minimum landing state is out of range");
    if (options.occupied_y && options.occupied_y->first >= options.occupied_y->second)
        fail("Occupied Y bounds must be nonempty");
    for (const auto& contact : contacts) {
        if (contact.state < 1 || contact.state > n) fail("vertical contact state is out of range");
        if (contact.direction != -1 && contact.direction != 1) fail("Vertical contact direction must be -1 or 1");
    }
    std::vector<VerticalContact> selected = merge_vertical_contacts(contacts);
    if (threshold < 0) fail("Velocity threshold must be nonnegative");
    std::vector<std::optional<double>> jumps;
    for (const std::optional<double>& j : jump) jumps.push_back(j);
    std::vector<VerticalContactRow> rows = vertical_rows(selected);
    auto inside = [&](double y) {
        return options.occupied_y->first <= y && y < options.occupied_y->second;
    };

    Trace trace;
    double y = initial.position, vy = initial.velocity;
    bool ground = initial.on_ground, landed = false;
    trace.position.push_back(y);
    trace.velocity.push_back(vy);
    trace.on_ground.push_back(ground);
    for (std::int64_t t = 0; t < n; ++t) {
        if (options.occupied_y && ladder[t] && !inside(y)) {
            trace.failures.push_back({t, VerticalFailureReason::occupied_y_outside_region, {}, {}});
            break;
        }
        if (options.target_top) {
            // The tick's movement before contacts (vertical_move).
            double movement = std::fabs(vy) < threshold ? 0.0 : vy;
            if (jumps[t]) movement = *jumps[t];
            if (ladder[t]) {
                if (-0.15 > movement) movement = -0.15;
                if (sneak[t] && movement < 0) movement = 0.0;
            }
            double top = *options.target_top;
            if (t + 1 >= options.min_landing_state && movement < 0 && y >= top &&
                (y + movement) < top &&
                std::none_of(selected.begin(), selected.end(),
                             [&](const VerticalContact& c) { return c.state == t + 1; })) {
                VerticalContact landing;
                landing.state = t + 1;
                landing.plane = top;
                landing.direction = -1;
                selected.push_back(landing);
                rows = vertical_rows(selected);
            }
        }
        StepResult step = vertical_step(rows, jumps, sneak, threshold, t, y, vy, ladder[t], ground, 0, &trace.failures);
        y = step.proposed;
        ground = step.ground;
        vy = vertical_carry(step.carry, ladder[t + 1], hit[t]);
        trace.position.push_back(y);
        trace.velocity.push_back(vy);
        trace.on_ground.push_back(ground);
        trace.movement.push_back(step.carry);
        trace.climb_refreshed.push_back(ladder[t + 1] && hit[t]);
        if (options.occupied_y && ladder[t + 1] && !inside(y)) {
            trace.failures.push_back({t + 1, VerticalFailureReason::occupied_y_outside_region, {}, {}});
            break;
        }
        if (ground && std::any_of(selected.begin(), selected.end(), [&](const VerticalContact& c) {
                return c.state == t + 1 && c.direction < 0 && !c.movement_case;
            })) {
            landed = true;
            if (options.stop_on_landing) break;
        }
    }
    const auto count = static_cast<std::int64_t>(trace.movement.size());
    const auto first = [count](const auto& values, std::int64_t extra) {
        using T = std::decay_t<decltype(values)>;
        return T(values.begin(), values.begin() + count + extra);
    };
    trace.status = !trace.failures.empty() ? TraceStatus::invalid
                   : landed                ? TraceStatus::landed
                                           : TraceStatus::simulated;
    trace.ticks = count;
    trace.ladder_ticks = first(ladder, 1);
    trace.sneak = first(sneak, 0);
    trace.hit = first(hit, 0);
    const bool previous = count ? hit[count - 1] : initial.previous_horizontal_collision;
    trace.resume = {trace.on_ground.back(), ladder[count], previous, trace.position.back(), trace.velocity.back()};
    VerticalTrace& vertical = trace.vertical;
    for (const VerticalContact& c : selected)
        if (c.state <= count) vertical.contacts.push_back(c);
    vertical.jump_velocity = first(jump, 0);
    vertical.sneak = trace.sneak;
    vertical.on_ground = initial.on_ground;
    vertical.previous_horizontal_collision = initial.previous_horizontal_collision;
    vertical.position = initial.position;
    vertical.velocity = initial.velocity;
    vertical.threshold = threshold;
    vertical.profile = "minecraft-1.8.9";
    return trace;
}

std::vector<std::optional<double>> jump_impulses(const std::vector<bool>& jump) {
    std::vector<std::optional<double>> out;
    for (bool j : jump) out.push_back(j ? std::optional<double>{kJumpVelocity} : std::optional<double>{});
    return out;
}

std::vector<VerticalContactRow> vertical_rows(const std::vector<VerticalContact>& contacts) {
    std::vector<VerticalContactRow> rows;
    for (const VerticalContact& c : contacts) {
        VerticalContactRow row{c.state, c.direction, c.plane, false, std::nullopt, std::nullopt, std::nullopt, std::nullopt};
        if (c.movement_case) {
            row.movement_case = *c.movement_case;
            row.lower_height = c.lower_height;
            row.higher_height = c.higher_height;
            row.clearance = c.clearance;
        } else {
            row.step = c.step.value_or(false);
        }
        rows.push_back(std::move(row));
    }
    return rows;
}

}  // namespace pkc
