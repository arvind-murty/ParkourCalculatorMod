// The natural jump: one heading held at full acceleration through a jump's ticks, aimed at the next guide point.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"

namespace pkc::frame {

struct JumpStart {  // the state the jump's first tick starts from
    std::array<double, 2> position{}, velocity{};  // X, Z
};

// fits: every row met. fit_tick: the tick whose region sets fit (which constraint binds), absent when fit is 1.
// heading: radians, the acceleration's angle from +X toward +Z. positions and velocities (the replay's velocity after
// friction): every state. distance: landing to target. miss: the worst row violation, 0 when it fits.
struct NaturalJump {
    bool fits = false;
    double fit = 1.;
    std::optional<std::int64_t> fit_tick;
    double heading{};
    std::vector<std::array<double, 2>> positions, velocities;
    double distance{}, miss{};
};

// The heading held from the coast point at `target` (the next guide point), and how well it meets the jump's own rows.
// - coefficients: the relaxed model's magnitude and friction per tick, through the landing (the gate's analysis model
//   gives them).
// - rows: single-tick X/Z rows with t1 counted from the jump's start (1 is the state after its first tick), such as
//   the landing region or a ceiling region.
// Held heading u = (cos heading, sin heading) puts state t at p + alpha_t v + beta_t u. The rows never turn the
// heading: the guide point decides which side of each region is tight, and fit measures how far the aimed jump
// carries past it. Fit is a weighting, not a cut-off: per tick with rows, 1 less the state's distance from the region
// the rows bound over its distance from the start, the lowest over those ticks, floored at 0 (1 when every state
// meets its rows); it falls off with the miss whether the jump overshoots, falls short or passes beside the region.
NaturalJump natural_jump(const JumpStart& start, const Model& coefficients, std::array<double, 2> target,
                         const std::vector<ConstraintRow>& rows);

// The same jump held at `heading` instead of the aimed one (a sweep's turned heading); `target` only sets distance.
NaturalJump natural_jump_at(const JumpStart& start, const Model& coefficients, double heading,
                            std::array<double, 2> target, const std::vector<ConstraintRow>& rows);

}  // namespace pkc::frame
