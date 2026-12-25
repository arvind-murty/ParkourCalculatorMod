// Normal-landing traces and choice builders.
#include "pkc/movement/normal.hpp"

#include <algorithm>

#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

Trace replay(const ScalarState& initial, std::int64_t ticks, bool jumping, const std::vector<VerticalContact>& vertical,
             const std::vector<ContactEvent>& finite, double threshold) {
    std::vector<bool> hit(ticks, false), jump(ticks, false);
    for (const auto& c : finite)
        if (c.axis != Axis::y && c.offset >= 0 && c.offset < ticks) hit[c.offset] = true;
    if (ticks) jump[0] = jumping;
    return trace_ladder_schedule(initial, std::vector<bool>(ticks + 1, false), std::vector<bool>(ticks, false), hit,
                                 jump_impulses(jump), vertical, threshold);
}

std::optional<std::int64_t> first_descent(const Trace& trace, double top) {
    for (std::size_t t = 0; t < trace.movement.size(); ++t)
        if (trace.movement[t] < 0 && trace.position[t] >= top && top > trace.position[t + 1])
            return static_cast<std::int64_t>(t);
    return std::nullopt;
}

std::optional<std::int64_t> first_rise(const Trace& trace, double plane) {
    for (std::size_t t = 0; t < trace.movement.size(); ++t)
        if (trace.movement[t] > 0 && trace.position[t] <= plane && plane < trace.position[t + 1])
            return static_cast<std::int64_t>(t);
    return std::nullopt;
}

ScalarState rest_state(double feet) { return {true, feet, false, -kGravity * kYDrag}; }

double jump_rise() {
    static const double rise = [] {
        Trace trace = replay(rest_state(0.), 20, true, {}, {}, kVerticalThreshold);
        double best = trace.position.front();
        for (const auto& p : trace.position) best = std::max(best, p);
        return best;
    }();
    return rise;
}

std::int64_t flat_jump_ticks() {
    static const std::int64_t ticks =
        *first_descent(replay(rest_state(0.), 30, true, {}, {}, kVerticalThreshold), 0.) + 1;
    return ticks;
}

std::int64_t max_takeoff_run_ticks() { return flat_jump_ticks() - 1; }

void require_rest(const GenerationContext& context, double feet) {
    const ScalarState rested = rest_state(feet);
    const ScalarState& state = context.state;
    if (state.on_ground && state.position == rested.position && state.velocity == rested.velocity &&
        !state.previous_horizontal_collision && context.threshold == kVerticalThreshold)
        return;
    fail("Generation runs from rest at " + float_text(feet) + "; this state is " +
         (state.on_ground ? "grounded" : "in the air") + " at " + float_text(state.position) + " moving " +
         float_text(state.velocity) + (state.previous_horizontal_collision ? " after a collision" : "") +
         " with threshold " + float_text(context.threshold));
}

const std::shared_ptr<const Trace>& free_trace(const GenerationContext& context, bool jumping) {
    require_rest(context, context.state.position);
    return context_geometry(context).free_trace(context.state.position, jumping);
}

Trace trace_head(const Trace& trace, std::int64_t ticks) {
    if (trace.status != TraceStatus::simulated || !trace.vertical.contacts.empty() || ticks < 1 ||
        ticks > trace.ticks)
        fail("A trace's head needs a free trace at least " + std::to_string(ticks) + " inputs long");
    const auto n = static_cast<std::ptrdiff_t>(ticks);
    const auto head = [n](const auto& values, std::ptrdiff_t extra) {
        using T = std::decay_t<decltype(values)>;
        return T(values.begin(), values.begin() + n + extra);
    };
    Trace out = trace;
    out.ticks = ticks;
    out.position = head(trace.position, 1);
    out.velocity = head(trace.velocity, 1);
    out.on_ground = head(trace.on_ground, 1);
    out.movement = head(trace.movement, 0);
    out.climb_refreshed = head(trace.climb_refreshed, 0);
    out.ladder_ticks = head(trace.ladder_ticks, 1);
    out.sneak = head(trace.sneak, 0);
    out.hit = head(trace.hit, 0);
    out.vertical.jump_velocity = head(trace.vertical.jump_velocity, 0);
    out.vertical.sneak = out.sneak;
    out.resume = {out.on_ground.back(), out.ladder_ticks.back(), out.hit.back(), out.position.back(),
                  out.velocity.back()};
    return out;
}

std::optional<MovementChoice> event_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, std::int64_t duration, bool jumping,
                                           ChoiceParts parts) {
    Trace trace = replay(initial, duration, jumping, parts.vertical, parts.finite, context.threshold);
    if (trace.status == TraceStatus::invalid) return std::nullopt;
    return movement_choice(kind, initial, trace, std::move(parts.finite), std::move(parts.cases),
                           std::move(parts.constraints), std::move(parts.support), parts.landing_phase);
}

VerticalContact case_contact(const CaseEvent& event) {
    VerticalContact contact;
    contact.movement_case = event.movement_case;
    contact.plane = event.plane;
    contact.lower_height = event.lower_height;
    contact.higher_height = event.higher_height;
    contact.clearance = event.clearance;
    contact.state = event.input + 1;
    contact.direction = -1;
    return contact;
}

std::optional<MovementChoice> named_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, CaseEvent event, bool jumping,
                                           std::vector<ConstraintRow> constraints,
                                           std::vector<ContactEvent> finite, std::optional<std::string> support,
                                           std::optional<VerticalContact> landing) {
    event.type = kind;
    const std::int64_t duration = landing ? landing->state : event.input + 1;
    ChoiceParts parts;
    parts.vertical = {case_contact(event)};
    if (landing) {
        parts.vertical.push_back(*landing);
        parts.landing_phase = LandingPhase::pre;
    }
    parts.finite = std::move(finite);
    parts.cases = {std::move(event)};
    parts.constraints = std::move(constraints);
    parts.support = std::move(support);
    return event_choice(context, kind, initial, duration, jumping, std::move(parts));
}

}  // namespace pkc
