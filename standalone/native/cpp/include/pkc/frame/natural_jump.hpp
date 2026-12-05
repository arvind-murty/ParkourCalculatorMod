// The natural jump: one heading held at full acceleration through a jump's ticks, aimed at the next guide point.
#pragma once

#include "pkc/value.hpp"

namespace pkc::frame {

// The heading held from the coast point at `target`, and how well it meets the jump's own rows.
// - start: {"position": [x, z], "velocity": [vx, vz]}, the state the jump's first tick starts from.
// - coefficients: {"magnitude": [...], "friction": [...]}, the relaxed model's per tick, through the landing (the
//   gate's analysis model gives them).
// - target: [x, z], the next guide point.
// - rows: single-tick X/Z rows {"mode", "t1", "cmp", "rhs"} with t1 counted from the jump's start (1 is the state
//   after its first tick), such as the landing region or a ceiling region.
// Held heading u = (cos heading, sin heading) puts state t at p + alpha_t v + beta_t u. The rows never turn the
// heading: the guide point decides which side of each region is tight, and fit measures how far the aimed jump
// carries past it. Fit is a weighting, not a cut-off: per tick with rows, 1 less the state's distance from the region
// the rows bound over its distance from the start, the lowest over those ticks, floored at 0 (1 when every state
// meets its rows); it falls off with the miss whether the jump overshoots, falls short or passes beside the region.
// Returns {fits (every row met), fit, fitTick (the tick whose region sets fit: which constraint binds; null when fit is
// 1), heading (radians, the acceleration's angle from +X toward +Z), positions [[x, z]] and velocities [[vx, vz]] (the
// replay's velocity after friction) for every state, distance (landing to target), miss (the worst row violation: 0
// when it fits)}.
Value natural_jump(const Value& start, const Value& coefficients, const Value& target, const Value& rows);

// The same jump held at `heading` instead of the aimed one (a sweep's turned heading); `target` only sets distance.
Value natural_jump_at(const Value& start, const Value& coefficients, double heading, const Value& target,
                      const Value& rows);

}  // namespace pkc::frame
