// Normal landings and the traces every open generator builds on.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/generation.hpp"

namespace pkc {

// Standing on the ground at `feet`: no collision, the rest carry velocity (a grounded tick's carry). Every grounded
// decision is in this state, and the transfer table's traces start from it.
ScalarState rest_state(double feet);

// Trace vertical motion from `initial` for `ticks` inputs without ladder or sneak.
Trace replay(const ScalarState& initial, std::int64_t ticks, bool jumping, const std::vector<VerticalContact>& vertical,
             const std::vector<ContactEvent>& finite, double threshold);

std::optional<std::int64_t> first_descent(const Trace& trace, double top);
// The first input whose rise passes `plane` (an underside's): the hit input of a jump meeting it.
std::optional<std::int64_t> first_rise(const Trace& trace, double plane);

double jump_rise();                  // JUMP_RISE
std::int64_t flat_jump_ticks();      // FLAT_JUMP_TICKS
std::int64_t max_takeoff_run_ticks();  // MAX_TAKEOFF_RUN_TICKS

struct Approach {
    bool jumping;
    Trace trace;
};
std::vector<Approach> approaches(const GenerationContext& context);
std::vector<Approach> choice_approaches(const GenerationContext& context);

struct ChoiceParts {  // event_choice's keyword arguments
    std::vector<VerticalContact> vertical;
    std::vector<ContactEvent> finite;
    std::vector<CaseEvent> cases;
    std::vector<ConstraintRow> constraints;
    std::optional<std::string> support;
    LandingPhase landing_phase = LandingPhase::post;
};

std::optional<MovementChoice> event_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, std::int64_t duration, bool jumping,
                                           ChoiceParts parts);

// The vertical contact a case event makes: its case and heights, met at its input + 1.
VerticalContact case_contact(const CaseEvent& event);

// named_choice: `event` becomes the choice's one case event (its type set to `kind`), contacted at input + 1. With
// `landing`, the choice runs on to that landing's state and lands there (a slab boost's air tick onto its top).
std::optional<MovementChoice> named_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, CaseEvent event, bool jumping,
                                           std::vector<ConstraintRow> constraints,
                                           std::vector<ContactEvent> finite, std::optional<std::string> support,
                                           std::optional<VerticalContact> landing = std::nullopt);

}  // namespace pkc
