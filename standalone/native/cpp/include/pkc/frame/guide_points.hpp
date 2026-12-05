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
// (LE). The kind and blocks come from the row's name, never from geometry near it:
// - kind 'obstacle': a row that holds the player off named solids ('avoidance:<solids>', 'walk_off:<blocks>',
//   'earlier_floor:<block>'), with their blocks and corners [[x, z], [x, z]]: the ends of their expanded face on the
//   row's side.
// - kind 'support', 'ceiling' or 'wall': a region row ('contact:region') of a route contact event on a floor (landing
//   or step), a ceiling or a wall, with the blocks owning its boxes and its merged face as surface; 'support' also
//   for the route's own region rows ('initial:<i>:...', 'run:<i>:...', 'landing:<i>:...', 'contact:<i>:...') with
//   route block i, and its entry rows ('contact_enter:<leg>', 'contact_outside:<leg>') with the block the leg enters.
// - kind 'unmapped' otherwise (the named movement cases' own rows), with no blocks.
Value guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem);

// The route's contacts as distinct guide points, in tick order: each contact event (a landing or step on a floor, a
// ceiling, a wall; the take-off's own floor too) with the tick of its first region rows, that region [x lo, z lo,
// x hi, z hi] (null where a side is unbounded), its surface and blocks, and its point: the region's point nearest the
// next contact's point, the last one's nearest `beyond` [x, z] (the guide point past the sequence). A landing's point
// is the edge of its region toward where the route goes next.
Value contact_guides(const Value& scene, const Value& route, const Value& plan, const Value& beyond);

// The guide points whose rows are tight at `replay` (validate's or validate_controls' output, with the witness's
// vertical positions `y`), each with its slack. An obstacle point keeps the corners of its face at the witness's
// height that the player is at or past, or reaches before the next tick, whichever tick it binds at; a face pressed
// only along its middle keeps none.
Value tight_guide_points(const Value& scene, const Value& route, const Value& plan, const Value& problem,
                         const Value& replay, const Value& y);

// The corners [[x, z], [x, z]] of an obstacle cluster's side: the side of `solid`'s cluster on `axis` that a row
// `axis` GE (`lo`) or LE `rhs` holds the player beyond (an avoidance branch's row), the ends of the cluster's expanded
// face there at the obstacle's height. Null when `rhs` is not on that face.
Value side_corners(const Value& scene, std::int64_t solid, const std::string& axis, bool lo, double rhs);

// The corners [[x, z], ...] a player at height `feet` can pass around `solid`'s cluster: the outer corners of the
// union of its members' expanded boxes beside those feet (the solid's own always), in x then z order. Real box
// corners, never the cluster's bounding box, so they equal the tight corners of a row on the same faces.
Value cluster_corners(const Value& scene, std::int64_t solid, double feet);

}  // namespace pkc::frame
