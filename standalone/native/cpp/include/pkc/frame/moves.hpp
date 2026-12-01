// A move's facts for the proposal model: raw quantities a generated choice fixes before any solve.
#pragma once

#include <array>
#include <optional>

#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc::frame {

// The merged top face a grounded program stands on, as the search finds it (`program_faces`): the face named by its
// terminal support at its feet's height, as its bounding region [x lo, z lo, x hi, z hi] in player space.
std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program);

// The facts of `choice`, appended to `parent` as `child`, against the next guide point `target` [x, z]:
// - kind (frame::move_of), ticks, jumps (on its first input), onto (the face it ends grounded on, null in the air);
// - entries: per side its outside rows enter across, {axis, sign (the direction it moves across the plane), plane,
//   beyond (the face the player departs from reaches past the plane, so the player can stand behind it), heading
//   ('forward', 'sideways' or 'backward' against the direction from the departure face to `target`, O10's leg class)};
// - end: the region the move ends in: grounded, the merged top face it stands on (its terminal support at its feet,
//   as the search finds a program's face); ending in the air after a case (a slab boost, a grind), the expanded boxes
//   of the face or ceiling it heads for; otherwise its last contact;
// - progress: how much nearer `target` the end region is than the departure face (nearest points);
// - offset: how far the end region lies off the line from the departure face's centre to `target`.
// The departure face is the parent's face the same way; null fields where the parent stands on none (in the air).
Value choice_facts(const GenerationContext& context, const Program& parent, const MovementChoice& choice,
                   const Program& child, const std::array<double, 2>& target);

// The facts of the decision state `program` itself, shared by its moves, against the next guide point `target`:
// - ticks: its duration; groundTicks: its trailing grounded ticks (how long it has run on its face); airTicks: the
//   airborne ticks before those (how it landed), 0 when it never left the ground;
// - depth: how far its departure face reaches from its centre along the direction to `target`; gap: the face's
//   nearest distance to `target` (both null where it stands on no face).
Value state_facts(const GenerationContext& context, const Program& program, const std::array<double, 2>& target);

}  // namespace pkc::frame
