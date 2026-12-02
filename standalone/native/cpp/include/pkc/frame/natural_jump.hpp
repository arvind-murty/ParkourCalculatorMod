// The natural jump: one heading held at full acceleration through a jump's ticks, aimed at the next guide point.
#pragma once

#include "pkc/value.hpp"

namespace pkc::frame {

// The held heading whose landing lies nearest `target` among the headings meeting the jump's own rows.
// - start: {"position": [x, z], "velocity": [vx, vz]}, the state the jump's first tick starts from.
// - coefficients: {"magnitude": [...], "friction": [...]}, the relaxed model's per tick, through the landing (the
//   gate's analysis model gives them).
// - target: [x, z].
// - rows: single-tick X/Z rows {"mode", "t1", "cmp", "rhs"} with t1 counted from the jump's start (1 is the state
//   after its first tick), such as the landing region, an obstacle side or a ceiling region.
// Held heading u = (cos heading, sin heading) puts state t at p + alpha_t v + beta_t u, so the landings form a circle
// around the coast point and each row allows an arc of headings; the heading is the allowed one nearest to the one
// pointing from the coast point at the target. Returns {fits (some heading meets every row), heading (radians, the
// acceleration's angle from +X toward +Z), turn (radians the rows turned it away from the target), positions
// [[x, z]] for every state, distance (landing to target), miss (the worst row violation: 0 when it fits)}. When no
// heading meets every row, the heading is the unconstrained one.
Value natural_jump(const Value& start, const Value& coefficients, const Value& target, const Value& rows);

}  // namespace pkc::frame
