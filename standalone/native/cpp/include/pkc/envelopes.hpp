// reachability/intervals: conservative X/Z state boxes, interaction phases and
// travel radii for one movement model, and the interaction screens over them.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

inline constexpr double kRowWidening = 1e-7;  // how far a state box tightened by a row sits outside that row
// How far a state's interval may invert before it is a contradiction; a reader clipping to that state accepts the same.
inline constexpr double kIntervalTolerance = 1e-7;

using Interval = std::array<double, 2>;  // [lo, hi]

struct SpaceBox {  // keys X, Y, Z
    Interval x{}, y{}, z{};
};

// The boxes a tick's movement sweeps in its Y, then X, then Z phase.
struct PhaseBoxes {
    SpaceBox y, x, z;
};

// Why a reach analysis or a screen ruled something out (or not): shared by the reach contradiction and verdict, the
// disk relaxation's proof and the program proof, which copy one another's reasons.
enum class ProofReason {
    all_interaction_alternatives_excluded,
    contact_reach_contradiction,
    disk_control_relaxation_infeasible,
    entry_impossible,
    fit_position_unreachable,
    interaction_distance_unreachable,
    interaction_region_unreachable,
    interaction_row_unreachable,
    interval_reach_contradiction,
    launch_support_not_left,
    no_program,
    norm_reach_contradiction,
    not_ruled_out,
    required_interaction_unreachable,
    search_policy,
    vertical_schedule,
    window_outside_context
};

// Why no path reaches a state: its interval empties on an axis (interval_reach_contradiction), a contact plane is out
// of reach on an axis (contact_reach_contradiction), or its gap from an earlier state exceeds the travel bound between
// them (norm_reach_contradiction).
struct ReachContradiction {
    std::int64_t state = 0;
    std::optional<std::int64_t> axis, previous_state;
    ProofReason reason = ProofReason::interval_reach_contradiction;
    std::optional<double> gap, travel_upper_bound;
};

// The reachable states of a movement model. `contradiction` is null, or the proof that no path exists; `origin` is the
// exact start position, null for an interval start.
struct Envelopes {
    std::vector<SpaceBox> states;
    std::vector<PhaseBoxes> phases;
    std::vector<std::array<std::array<double, 2>, 2>> velocities;  // per state: (X, Z) lows, then (X, Z) highs
    std::optional<ReachContradiction> contradiction;
    std::vector<double> radii;  // the travel radius after each tick
    std::optional<std::array<double, 2>> origin;
    std::optional<Model> model;            // conditioning on rows rebuilds the envelopes over it
    std::optional<std::string> model_key;  // the digest of the model's coefficients
};

// A box an interaction reaches at `tick`: in the state itself, or in the Y, X or Z phase of that tick's movement.
struct InteractionRegion {
    std::int64_t tick = 0;
    MovementPhase phase = MovementPhase::state;
    Box bounds{};
    bool interior = false;  // the reach must overlap the box, not only touch it
};

// An interaction is reachable when every row and region is; one with alternatives when any alternative is.
struct Interaction {
    std::vector<ConstraintRow> rows;
    std::vector<InteractionRegion> regions;
    std::vector<Interaction> alternatives;
};

// The interaction reaching `bounds` at `tick` in any of `phases`: one single-region alternative per phase.
Interaction phase_alternatives(std::int64_t tick, const Box& bounds, const std::vector<MovementPhase>& phases,
                               bool interior);

Value to_value(const Envelopes& envelopes);
Envelopes envelopes_from_value(const Value& value);  // strict, as program_from_value

// The envelopes of `model`, without its model or model key (callers that need them attach them); `y` is each state's
// height when known.
Envelopes reachable_envelopes(const Model& model, const std::optional<std::vector<double>>& y,
                              std::optional<std::int64_t> parent_ticks);

// A row requirement a reach failed: the comparison and its right-hand side.
struct RowRequirement {
    Comparison cmp = Comparison::equal;
    double rhs{};
};

// Whether an interaction is reachable, and why. Not ruled out: not_ruled_out (or why the question was not asked).
// Ruled out: the envelopes' contradiction (its fields), every alternative excluded (all_interaction_alternatives_
// excluded with their verdicts), a row or region outside the reachable range at a tick and phase on an axis
// (interaction_row_unreachable, interaction_region_unreachable), a region farther than the travel radius
// (interaction_distance_unreachable), or the disk relaxation infeasible (disk_control_relaxation_infeasible). The gate
// adds a run-off's launch face it cannot leave (launch_support_not_left, with the face).
struct ReachVerdict {
    bool ruled_out = false;
    ProofReason reason = ProofReason::not_ruled_out;
    std::optional<std::int64_t> state, previous_state, tick;
    std::optional<MovementPhase> phase;
    std::optional<std::variant<std::int64_t, Axis>> axis;  // a contradiction's index, a reach's name
    std::optional<std::array<double, 2>> reachable;
    std::optional<std::variant<RowRequirement, std::array<double, 2>>> required;  // a row's, or a region's range
    std::optional<double> gap, travel_upper_bound;
    std::optional<std::string> relaxation, status;
    std::optional<std::string> face;
    std::optional<std::vector<ReachVerdict>> alternatives;
};

// The verdict of a contradiction: ruled out with its fields.
ReachVerdict contradiction_verdict(const ReachContradiction& contradiction);

// Whether `interaction` is reachable within `envelopes`.
ReachVerdict interaction_reachability(const Envelopes& envelopes, const Interaction& interaction);

// One interaction_reachability verdict per interaction.
std::vector<ReachVerdict> interaction_reachability_many(const Envelopes& envelopes,
                                                        const std::vector<Interaction>& interactions);

// Whether the single-state X/Z `rows` of a move appended at state `cut` (relative to it) contradict one another: their
// regions out of reach of each other by the ticks between. reachable_envelopes' own forward pass, interval passes and
// travel test over the move's ticks alone, with the move's push and friction per tick (`magnitudes`, `frictions`, its
// first tick first), from the reach, velocity bounds and travel speed of `approach` (envelopes with their model, over
// the program the move is appended to) at `cut`, testing travel between the constrained states only. None when the rows
// constrain fewer than two states or a state past the move's ticks.
std::optional<ReachContradiction> held_contradiction(const Envelopes& approach, std::int64_t cut,
                                                     const std::vector<ConstraintRow>& rows,
                                                     const std::vector<double>& magnitudes,
                                                     const std::vector<double>& frictions);

}  // namespace pkc
