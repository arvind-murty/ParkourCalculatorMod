// Vertical physics and vertical profiles. Arithmetic that reaches a trace uses Num, keeping integer and real kinds (canonical digests tell 1 from 1.0).
#include "pkc/vertical.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <type_traits>

#include "schema.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

bool same(const std::optional<Num>& a, const std::optional<Num>& b) {
    return a.has_value() == b.has_value() && (!a || a->value == b->value);
}

// The contacts merged on axis 1: one
// contact per state, sorted by state; the first of equal contacts is kept.
std::vector<VerticalContact> merge_vertical(const std::vector<VerticalContact>& contacts) {
    std::map<std::int64_t, const VerticalContact*> merged;
    for (const auto& contact : contacts) {
        auto [found, inserted] = merged.try_emplace(contact.state, &contact);
        if (inserted) continue;
        const VerticalContact& previous = *found->second;
        if (previous.plane.value != contact.plane.value || previous.direction != contact.direction ||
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

}  // namespace

Num vertical_move(const Num& threshold, const Nullable<Num>& jump, bool sneak, const Num& velocity, bool on_ladder) {
    Num movement = std::fabs(velocity.value) < threshold.value ? flt(0.) : velocity;
    if (jump.value) movement = *jump.value;
    if (on_ladder) {
        movement = num_max(movement, flt(-0.15));
        if (sneak && movement.value < 0) movement = flt(0.);
    }
    return movement;
}

Num vertical_move(const VerticalTrace& config, std::int64_t tick, const Num& velocity, bool on_ladder) {
    const auto t = static_cast<std::size_t>(tick);
    return vertical_move(config.threshold, config.jump_velocity.at(t), config.sneak.at(t), velocity, on_ladder);
}

Value vertical_move(const Object& config, std::int64_t tick, const Value& velocity, bool on_ladder) {
    const Value& jump = items(at(config, "jumpVelocity")).at(tick);
    return value(vertical_move(num(at(config, "threshold")), is_null(jump) ? Nullable<Num>{} : Nullable<Num>{num(jump)},
                               is_truthy(items(at(config, "sneak")).at(tick)), num(velocity), on_ladder));
}

StepResult vertical_step(const std::vector<VerticalContactRow>& contacts, const std::vector<std::optional<Num>>& jumps,
                         const std::vector<bool>& sneak, const Num& threshold, std::int64_t tick, const Num& position,
                         const Num& velocity, bool on_ladder, bool grounded, double tolerance,
                         std::vector<VerticalFailure>* failures) {
    auto failure = [&](std::int64_t state, const char* reason, std::optional<std::string> movement_case = std::nullopt,
                       std::optional<Num> short_by = std::nullopt) {
        if (failures) failures->push_back({state, reason, std::move(movement_case), short_by});
    };
    Num movement = std::abs(velocity.value) < threshold.value ? flt(0.0) : velocity;
    bool jumping = jumps[tick].has_value();
    if (jumping) movement = *jumps[tick];
    if (on_ladder) {
        if (-0.15 > movement.value) movement = flt(-0.15);
        if (sneak[tick] && movement.value < 0) movement = flt(0.0);
    }
    Num proposed = add(position, movement), carry = movement;
    bool ground = false, failed = jumping && !grounded;
    if (failed) failure(tick, "jump_requires_ground");
    for (const auto& contact : contacts) {
        if (contact.state != tick + 1) continue;
        const Num& plane = contact.plane;
        if (contact.movement_case) {
            const std::string& kind = *contact.movement_case;
            double delta = sub(plane, position).value;
            double lower = contact.lower_height ? contact.lower_height->value : position.value;
            double upper = contact.higher_height ? contact.higher_height->value : plane.value;
            double m = movement.value, y = position.value;
            bool valid = false;
            if (kind == "normal_step") {
                valid = grounded && !jumping && 0 < delta && delta <= kStepHeight + tolerance;
            } else if (kind == "slab_boost") {
                valid = grounded && jumping && m < delta && delta <= kStepHeight + tolerance;
            } else if (kind == "blip" || kind == "blip_up" || kind == "corner_blip" || kind == "corner_blip_up") {
                valid = !grounded && m < 0 && y >= lower && proposed.value < lower;
                if (kind == "blip") {
                    valid = valid && 0 <= delta && delta <= kStepHeight + tolerance;
                } else {
                    valid = valid && plane.value == y;
                    double gap = upper - y;
                    valid = valid && (kind == "blip_up" || kind == "corner_blip_up" ? y > upper
                                                                                : 0 <= gap && gap <= kStepHeight + tolerance);
                }
            } else if (kind == "corner_jump_cancel") {
                double gap = upper - y;
                valid = grounded && jumping && kJumpVelocity < gap && gap <= kStepHeight + tolerance &&
                        plane.value == y;
            } else if (kind == "grind") {
                double clearance = contact.clearance ? contact.clearance->value : -1;
                valid = grounded && jumping && 0 <= clearance && clearance < m && plane.value == y;
            }
            if (valid) {
                proposed = plane;
                carry = flt(0.0);
                ground = kind == "normal_step" || kind == "blip" || kind == "blip_up" || kind == "corner_blip" ||
                         kind == "corner_blip_up";
            } else {
                failed = true;
                failure(tick + 1, "invalid_movement_case", kind);
            }
        } else if (contact.step) {
            double rise = sub(plane, position).value;
            bool valid = (grounded || movement.value < 0) && movement.value < rise && 0 < rise &&
                         rise <= kStepHeight + tolerance;
            if (valid) {
                proposed = plane;
                carry = flt(0.0);
                ground = movement.value < 0;
            } else {
                failed = true;
                failure(tick + 1, "invalid_step");
            }
        } else {
            Num direction = whole(contact.direction);
            Num approach = mul(direction, sub(position, plane));
            Num reach = mul(direction, sub(proposed, plane));
            if (approach.value > tolerance || reach.value < 0) {
                failed = true;
                Num short_by = num_max(num_max(approach, {-reach.value, reach.integral}), flt(0.0));
                failure(tick + 1, "missed_vertical_contact", std::nullopt, short_by);
            } else {
                proposed = plane;
                carry = flt(0.0);
                ground = contact.direction < 0 && movement.value < 0;
            }
        }
    }
    if (!std::isfinite(proposed.value) || !std::isfinite(carry.value)) fail("Non-finite vertical replay");
    return {proposed, carry, ground, failed};
}

Num vertical_carry(const Num& movement, bool on_ladder, bool previous_horizontal_collision) {
    if (on_ladder && previous_horizontal_collision) return flt(kClimbCarry);
    return mul(sub(movement, flt(kGravity)), flt(kYDrag));
}

Trace trace_ladder_schedule(const ScalarState& initial, const std::vector<bool>& ladder,
                            const std::vector<bool>& sneak, const std::vector<bool>& hit,
                            const std::vector<Nullable<Num>>& jump, const std::vector<VerticalContact>& contacts,
                            const Num& threshold, const TraceOptions& options) {
    const auto n = static_cast<std::int64_t>(hit.size());
    if (n < 1 || n > 200) fail("ticks is out of range");
    if (static_cast<std::int64_t>(ladder.size()) != n + 1) fail("ladder has the wrong length");
    if (static_cast<std::int64_t>(sneak.size()) != n) fail("Sneak has the wrong length");
    if (static_cast<std::int64_t>(jump.size()) != n) fail("Jump impulses have the wrong length");
    if (options.min_landing_state < 0 || options.min_landing_state > n)
        fail("minimum landing state is out of range");
    if (options.occupied_y && options.occupied_y->first.value >= options.occupied_y->second.value)
        fail("Occupied Y bounds must be nonempty");
    for (const auto& contact : contacts) {
        if (contact.state < 1 || contact.state > n) fail("vertical contact state is out of range");
        if (contact.direction != -1 && contact.direction != 1) fail("Vertical contact direction must be -1 or 1");
    }
    std::vector<VerticalContact> selected = merge_vertical(contacts);
    if (threshold.value < 0) fail("Velocity threshold must be nonnegative");
    std::vector<std::optional<Num>> jumps;
    for (const Nullable<Num>& j : jump) jumps.push_back(j.value);
    std::vector<VerticalContactRow> rows = vertical_rows(selected);
    auto inside = [&](const Num& y) {
        return options.occupied_y->first.value <= y.value && y.value < options.occupied_y->second.value;
    };

    Trace trace;
    Num y = initial.position, vy = initial.velocity;
    bool ground = initial.on_ground, landed = false;
    trace.position.push_back(y);
    trace.velocity.push_back(vy);
    trace.on_ground.push_back(ground);
    for (std::int64_t t = 0; t < n; ++t) {
        if (options.occupied_y && ladder[t] && !inside(y)) {
            trace.failures.push_back({t, "occupied_y_outside_region"});
            break;
        }
        if (options.target_top) {
            // The tick's movement before contacts (vertical_move).
            Num movement = std::fabs(vy.value) < threshold.value ? flt(0.0) : vy;
            if (jumps[t]) movement = *jumps[t];
            if (ladder[t]) {
                if (-0.15 > movement.value) movement = flt(-0.15);
                if (sneak[t] && movement.value < 0) movement = flt(0.0);
            }
            const Num& top = *options.target_top;
            if (t + 1 >= options.min_landing_state && movement.value < 0 && y.value >= top.value &&
                add(y, movement).value < top.value &&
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
            trace.failures.push_back({t + 1, "occupied_y_outside_region"});
            break;
        }
        if (ground && std::any_of(selected.begin(), selected.end(), [&](const VerticalContact& c) {
                return c.state == t + 1 && c.direction < 0 && (!c.movement_case || c.movement_case->empty());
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
    trace.status = !trace.failures.empty() ? "invalid" : landed ? "landed" : "simulated";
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

std::vector<Nullable<Num>> jump_impulses(const std::vector<bool>& jump) {
    std::vector<Nullable<Num>> out;
    for (bool j : jump) out.push_back(j ? Nullable<Num>{flt(kJumpVelocity)} : Nullable<Num>{});
    return out;
}

std::vector<VerticalContactRow> vertical_rows(const std::vector<VerticalContact>& contacts) {
    std::vector<VerticalContactRow> rows;
    for (const VerticalContact& c : contacts) {
        VerticalContactRow row{c.state, c.direction, c.plane, false, std::nullopt, std::nullopt, std::nullopt, std::nullopt};
        if (c.movement_case && !c.movement_case->empty()) {
            row.movement_case = c.movement_case;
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
