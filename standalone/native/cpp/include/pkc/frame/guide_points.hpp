// Guide points read off a solved witness: the block faces its tight rows bind.
#pragma once

#include <cstdint>
#include <string>

#include "pkc/value.hpp"

namespace pkc::frame {

// A row binds when its slack is at most the search's side slack.
inline constexpr double kTightSlack = 1e-3;

// The route's ground contacts in route order: {tick (of their region rows), region [x lo, z lo, x hi, z hi],
// surface (the merged top face), blocks (the owners of their boxes)}.
Value ground_contacts(const Value& scene, const Value& route, const Value& plan);

// The tight X and Z wall rows of `problem` at `replay` (validate's or validate_controls' output, with the witness's
// vertical positions `y`) as guide points, one per distinct row, in wall order:
// {tick, axis, side, coordinate (the row's rhs), slack, name, kind, blocks}; side is 'lo' when the row bounds the
// player from below (GE) and 'hi' from above (LE).
// - kind 'support': the rhs bounds the region of a ground contact the route schedules at that tick (a landing, a
//   run tick, the tick before a jump); blocks own that contact's boxes and surface is its merged top face.
// - kind 'obstacle': the rhs lies on a face of an expanded solid the player passes beside at that tick; blocks are
//   that solid's cluster, and corners [[x, z], ...] are the ends of the cluster's face the player is at or past, or
//   reaches before the next tick: the tight corners, which are the guide points whichever tick they bind at. A face
//   pressed only along its middle has none.
// - kind 'unmapped' otherwise, with no blocks.
Value tight_guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem,
                         const Value& replay, const Value& y);

// The corners [[x, z], [x, z]] of an obstacle cluster's side: the side of `solid`'s cluster on `axis` that a row
// `axis` GE (`lo`) or LE `rhs` holds the player beyond (an avoidance branch's row), the ends of the cluster's expanded
// face there at the obstacle's height. Null when `rhs` is not on that face.
Value side_corners(const Value& scene, std::int64_t solid, const std::string& axis, bool lo, double rhs);

}  // namespace pkc::frame
