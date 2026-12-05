// The sweep: a natural jump's heading turned off its aim, left and right, to find the headings a player would also
// consider: around an obstacle the aimed jump hits, or toward more room on its landing region.
#pragma once

#include <functional>

#include "pkc/value.hpp"

namespace pkc::frame {

// The aimed natural jump (natural_jump) and, per side, its heading turned by 5, 10, ..., 90 degrees (left turns
// counterclockwise: the heading grows from +X toward +Z). It presents options and never picks among them by score;
// fit, turn, distance and airtime are for the caller to weigh.
// - start, coefficients, target, rows: as natural_jump.
// - hit: given a natural_jump_at result, null when nothing is in the way; an object with `solid`, `tick` (the move
//   from state tick to tick + 1 of the jump's own positions where it hits), `axis`, `reason` and `corners`
//   [[x, z], ...] (the obstacle's, cluster_corners) when the jump hits something; an object with only `reason` when
//   the scene check fails without hitting anything (kept as the option's `sceneReason`).
// An option is {turn (radians off the aimed heading), heading, fit, fitTick, distance, hit (null or {solid, tick,
// axis, reason})} plus `sceneReason` when set. Each side walks its samples from the aimed option and ends at the
// first option that is clear (no hit) with fit 1, turning further only costing aim; its stops, in turn order, are
// options with `trigger` and `corner` [x, z]:
// - "obstacle": the previous option hits and the sample is clear; refined by 3 bisection steps to the clear end,
//   with `cleared` (the solid the last hitting heading hit) and the corner of that hit nearest where that heading,
//   which barely hits, clips it: the corner the cleared path goes around; and `touched`, every corner of the hit
//   the cleared path passes within the refinement's own error (a path flush along a face touches both its ends).
// - "landing": the previous option (or obstacle stop) is clear with fit below 1 and the sample is clear with fit 1;
//   refined by 3 bisection steps to the clear fit-1 end; the corner is the stop's state at the tick whose region
//   bound the unfit end (the landing region's edge, or a ceiling's).
// - "best_fit": the side never reaches a clear fit-1 option: its clear sample of highest fit (the nearest turn on
//   ties), with its state at its fitTick as the corner; left out when a stop already sits at that heading.
// An aimed jump that is clear with fit 1 has no stops. Returns {aimed, left: {stops, samples}, right: {...}}.
Value sweep(const Value& start, const Value& coefficients, const Value& target, const Value& rows,
            const std::function<Value(const Value& jump)>& hit);

}  // namespace pkc::frame
