// Guide points read off a solved witness: the block faces its tight rows bind.
#pragma once

#include "pkc/value.hpp"

namespace pkc::frame {

// A row binds when its slack is at most the search's side slack.
inline constexpr double kTightSlack = 1e-3;

// The route's ground contacts in route order: {tick (of their region rows), region [x lo, z lo, x hi, z hi], blocks
// (the owners of their boxes)}.
Value ground_contacts(const Value& scene, const Value& route, const Value& plan);

// The tight X and Z wall rows of `problem` at `replay` (validate's or validate_controls' output, with the witness's
// vertical positions `y`) as guide points, one per distinct row, in wall order:
// {tick, axis, side, coordinate (the row's rhs), slack, name, kind, blocks}; side is 'lo' when the row bounds the
// player from below (GE) and 'hi' from above (LE).
// - kind 'support': the rhs bounds the region of a ground contact the route schedules at that tick (a landing, a
//   run tick, the tick before a jump); blocks own that contact's boxes.
// - kind 'obstacle': the rhs lies on a face of an expanded solid the player passes beside at that tick; blocks own
//   the nearest such solid.
// - kind 'unmapped' otherwise, with no blocks.
Value tight_guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem,
                         const Value& replay, const Value& y);

}  // namespace pkc::frame
