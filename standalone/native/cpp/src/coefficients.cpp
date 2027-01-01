// Movement coefficients from the generated tables; every coefficient is a float.
#include "pkc/coefficients.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "value_ops.hpp"

namespace pkc {
namespace {

struct SharedRow {
    std::array<bool, 7> key;
    std::array<double, 5> values;  // magnitude, friction, base, moveForward, moveStrafe
    std::optional<double> jump_velocity;  // unread: the plan's vertical setup carries the same jump speeds
};

struct LegacyRow {
    std::uint32_t bits;
    std::array<bool, 5> key;
    std::array<double, 3> values;  // magnitude, friction, base
};

#include "coefficient_tables.inc"

// A lookup the coefficient tables do not cover; the message names the missing key.
template <std::size_t N>
[[noreturn]] void missing_row(const std::array<bool, N>& key, std::optional<std::uint32_t> bits = std::nullopt) {
    std::string text = "No coefficient table row for (";
    if (bits) text += std::to_string(*bits) + ", ";
    for (std::size_t i = 0; i < N; ++i) text += (i ? ", " : "") + std::string(key[i] ? "true" : "false");
    fail(text + ")");
}

void check_schedule(const CoefficientRequest& request) {
    if (request.jump.empty() || request.jump.size() != request.grounded.size()) fail("Invalid movement schedule");
}

Coefficients shared(const CoefficientRequest& request) {
    check_schedule(request);
    const std::vector<bool>& grounded = request.grounded;
    const std::vector<bool>& jump = request.jump;
    const std::size_t n = jump.size();
    std::vector<bool> sneak = request.sneak.value_or(std::vector<bool>(n, false));
    if (sneak.size() < n) fail("sneak is shorter than the movement schedule");
    sneak.resize(n);
    std::vector<bool> hits(n + 1, false);
    hits[0] = request.previous_horizontal_collision;
    for (const ContactState& contact : request.contacts) {
        if (contact.axis == 1) continue;
        if (contact.state <= 0 || contact.state > static_cast<std::int64_t>(n)) fail("Invalid prescribed wall state");
        hits[contact.state] = true;
    }
    std::vector<std::optional<WeakerPress>> pressed(n);
    if (request.pressed_ticks)
        for (const PressedTick& p : *request.pressed_ticks) pressed.at(static_cast<std::size_t>(p.input)) = p.press;
    Coefficients out;
    CompiledMovement movement{kSharedProfileLabel, kSharedCompilerLabel, hits, grounded, {}, {}, {}, {}};
    bool previous = request.inputs.incoming_sprint;
    int cooldown = 0;
    for (std::size_t t = 0; t < n; ++t) {
        cooldown = std::max(0, cooldown - 1);
        bool fires = jump[t] && grounded[t] && cooldown == 0;
        if (fires) cooldown = 10;
        if (!jump[t]) cooldown = 0;
        const bool back = pressed[t] == WeakerPress::no_sprint;
        bool diagonal = pressed[t] || (request.inputs.force45 && !(jump[t] && grounded[t]));
        // With W held (always but on `back` ticks, and then the sprint key is held right behind them), the double-tap path
        // cannot start sprint after the first input and a held key reapplies sprint when its 600-tick timer expires.
        bool current = (previous || request.inputs.sprint) && !sneak[t] && !hits[t] && !back;
        std::array<bool, 7> key = {grounded[t], diagonal, sneak[t], current, previous, fires, back};
        const auto* row = std::find_if(std::begin(kSharedRows), std::end(kSharedRows),
                                       [&](const SharedRow& candidate) { return candidate.key == key; });
        if (row == std::end(kSharedRows)) missing_row(key);
        out.magnitude.push_back(row->values[0]);
        out.friction.push_back(row->values[1]);
        out.base.push_back(row->values[2]);
        movement.move_forward.push_back(row->values[3]);
        movement.move_strafe.push_back(row->values[4]);
        movement.sprinting.push_back(current);
        movement.air_sprinting.push_back(previous);
        previous = current;
    }
    out.movement = std::move(movement);
    out.label = kSharedModelLabel;
    return out;
}

Coefficients legacy(const CoefficientRequest& request) {
    check_schedule(request);
    const InputPolicy& inputs = request.inputs;
    const double forward = inputs.forward;
    if (inputs.strafe != 0 || std::abs(forward - kLegacyForward) > kLegacyForwardTolerance)
        fail("Legacy coefficients cover forward movement without strafe");
    // legacy_forward_bits: Gson reads a float field as the parsed double cast to float.
    float narrowed = static_cast<float>(forward);
    std::uint32_t bits;
    std::memcpy(&bits, &narrowed, sizeof bits);
    Coefficients out;
    for (std::size_t t = 0; t < request.jump.size(); ++t) {
        std::array<bool, 5> key = {request.grounded[t], request.jump[t], inputs.sprint,
                                   t == 0 ? inputs.incoming_sprint : inputs.sprint, inputs.force45};
        const auto* row = std::find_if(std::begin(kLegacyRows), std::end(kLegacyRows), [&](const LegacyRow& candidate) {
            return candidate.bits == bits && candidate.key == key;
        });
        if (row == std::end(kLegacyRows)) missing_row(key, bits);
        out.magnitude.push_back(row->values[0]);
        out.friction.push_back(row->values[1]);
        out.base.push_back(row->values[2]);
    }
    out.label = kLegacyModel;
    return out;
}

}  // namespace

CoefficientRequest coefficient_request(const Route& route, const Plan& plan) {
    CoefficientRequest request{plan.grounded, plan.jump, route.inputs, false, {}, {}, false};
    if (route.shared_movement.value_or(false)) {
        request.shared_movement = true;
        for (const SceneContact& c : plan.scene_contacts) request.contacts.push_back({c.state, c.axis});
        request.sneak = plan.sneak;
        request.pressed_ticks = plan.pressed_ticks;
        if (plan.vertical) request.previous_horizontal_collision = plan.vertical->previous_horizontal_collision;
    }
    return request;
}

Coefficients compile_coefficients(const CoefficientRequest& request) {
    return request.shared_movement ? shared(request) : legacy(request);
}

std::pair<CoefficientRequest, std::int64_t> continued_request(const CoefficientRequest& request,
                                                             const CompiledMovement& head, std::int64_t first) {
    check_schedule(request);
    if (!request.shared_movement || first < 0 || first >= static_cast<std::int64_t>(request.jump.size()))
        fail("Invalid continued schedule");
    std::int64_t start = first;
    while (start > 0 && request.jump[static_cast<std::size_t>(start - 1)]) --start;
    const auto from = [&](const std::vector<bool>& flags) {
        return std::vector<bool>(flags.begin() + start, flags.end());
    };
    CoefficientRequest out{from(request.grounded), from(request.jump), request.inputs, true, {}, {}, false};
    out.inputs.incoming_sprint = head.air_sprinting.at(static_cast<std::size_t>(start));
    out.previous_horizontal_collision = head.horizontal_collision.at(static_cast<std::size_t>(start));
    for (const ContactState& contact : request.contacts)
        if (contact.state > start) out.contacts.push_back({contact.state - start, contact.axis});
    if (request.sneak) out.sneak = from(*request.sneak);
    if (request.pressed_ticks) {
        out.pressed_ticks.emplace();
        for (const PressedTick& p : *request.pressed_ticks)
            if (p.input >= start) out.pressed_ticks->push_back({p.input - start, p.press});
    }
    return {std::move(out), start};
}

}  // namespace pkc
