// Guide points: the block faces a route's X and Z rows bind, read off what built each row.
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

// Every single-tick X or Z inequality row of `problem` (compiled from `route` and its `plan`) as a guide point, before
// any solve: the rows that can turn tight. One per distinct row, in wall order: {tick, axis, side, coordinate (the
// row's rhs), name, kind, blocks}; side is 'lo' when the row bounds the player from below (GE) and 'hi' from above
// (LE). The kind and blocks come from the row itself, never from geometry near it:
// - kind 'obstacle': a row that holds the player off named solids ('avoidance:<solids>', 'walk_off:<blocks>',
//   'earlier_floor:<block>'), with their blocks and corners [[x, z], [x, z]]: the ends of their expanded face on the
//   row's side.
// - kind 'support', 'ceiling' or 'wall': a row bounding the same region at the same tick as a region row of a route
//   contact event on a floor (landing or step), a ceiling or a wall, with the blocks owning its boxes and its merged
//   face as surface; 'support' also for the start block's rows ('initial:0:...').
// - kind 'unmapped' otherwise (the named movement cases' own rows, or a kept route-level row whose contact this route
//   does not schedule), with no blocks.
Value guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem);

// The guide points whose rows are tight at `replay` (validate's or validate_controls' output), each with its slack. An
// obstacle point keeps the corners the player is at or past, or reaches before the next tick, whichever tick it binds
// at; a face pressed only along its middle keeps none.
Value tight_guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem,
                         const Value& replay);

// The corners [[x, z], [x, z]] of an obstacle cluster's side: the side of `solid`'s cluster on `axis` that a row
// `axis` GE (`lo`) or LE `rhs` holds the player beyond (an avoidance branch's row), the ends of the cluster's expanded
// face there at the obstacle's height. Null when `rhs` is not on that face.
Value side_corners(const Value& scene, std::int64_t solid, const std::string& axis, bool lo, double rhs);

}  // namespace pkc::frame
