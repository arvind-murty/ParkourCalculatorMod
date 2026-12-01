// A move's facts for the proposal model: raw quantities a generated choice fixes before any solve.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc::frame {

// The merged top face a grounded program stands on, as the search finds it (`program_faces`): the face named by its
// terminal support at its feet's height, as its bounding region [x lo, z lo, x hi, z hi] in player space.
std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program);

// The facts of `choice`, appended to `parent` as `child`, against the frame's guide points `route` ([x, z] each, from
// the frame's start to its target, the last one `target`):
// - kind (frame::move_of), ticks, jumps (on its first input), onto (the face it ends grounded on, null in the air);
// - entries: per side its outside rows enter across, {axis, sign (the direction it moves across the plane), plane,
//   beyond (the face the player departs from reaches past the plane, so the player can stand behind it), heading
//   ('forward', 'sideways' or 'backward' against the direction from the departure face to `target`, O10's leg class)};
// - end: the region the move ends in: grounded, the merged top face it stands on (its terminal support at its feet,
//   as the search finds a program's face); ending in the air after a case (a slab boost, a grind), the expanded boxes
//   of the face or ceiling it heads for; otherwise its last contact;
// - progress: how much nearer `target` the end region is than the departure face (nearest points);
// - offset: how far the end region lies off the line from the departure face's centre to `target`;
// - routeProgress: how much further along `route` the end region's centre lies than the departure's (the arc length
//   of each one's nearest point on it), negative for a move back along the route.
// The departure is the parent's face the same way; in the air after a case at or after its take-off, the region that
// case heads for (the face a slab boost steps onto, the ceiling a grind enters under); null fields where neither.
Value choice_facts(const GenerationContext& context, const Program& parent, const MovementChoice& choice,
                   const Program& child, const std::vector<std::array<double, 2>>& route);

// The facts of the decision state `program` itself, shared by its moves, against the frame's guide points `route`:
// - ticks: its duration; groundTicks: its trailing grounded ticks (how long it has run on its face); airTicks: the
//   airborne ticks before those (how it landed), 0 when it never left the ground;
// - depth: how far its departure (as choice_facts finds it) reaches from its centre along the direction to the target;
//   gap: its nearest distance to the target; routeLeft: the route's length past its centre's nearest point (all null
//   where it has no departure).
Value state_facts(const GenerationContext& context, const Program& program,
                  const std::vector<std::array<double, 2>>& route);

}  // namespace pkc::frame
