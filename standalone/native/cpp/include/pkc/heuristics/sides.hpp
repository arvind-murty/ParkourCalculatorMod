// O12: which sides of a stepping move entered from several sides are forward, wait for them, or are backward.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <cstddef>
#include <set>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// How far inside a side's entry row a decision point still faces that side (user, 2026-12-11): a solved point within
// float noise of the face's edge stands outside it.
inline constexpr double kFacedTolerance = 1e-3;

// Whether the decision point already satisfies the side's entry row, within kFacedTolerance: there is a straight line
// from it to that side.
bool forward_side(const ConstraintRow& row, const std::vector<double>& point);

// A side's role: forward (tried first), held (waits for the forward sides: released once they are tight, fail or are
// not generated), or backward, held until its decision is exhausted (behind: opposite a side the decision point
// faces; against_guide: no side faces it and the guide leg disallows the entry).
enum class SideRole { forward, held, behind, against_guide };

// The role of the side entered by `entered` (its outside row) among `edges` (the outside rows of every horizontal edge
// of the face, exposed or not, so a forward side the case cannot use still counts) at the decision `point`. `allowed`
// is the moves an ordinary decision's guide leg allows; a turnaround has none and calls no side backward. `hit`, the
// outside rows of the edges whose side the decision's witness hit and deferred (all facing one way), replaces the
// sides the point faces: those edges are forward, wherever the point stands.
SideRole side_role(const ConstraintRow& entered, const std::vector<ConstraintRow>& edges,
                   const std::vector<double>& point, const std::set<Move>* allowed,
                   const std::vector<ConstraintRow>& hit = {});

// A move's role from its judged crossings' roles, in the move's order (one or two; a grind's, corner jump cancel's or
// slab boost's crossing first): the first backward one (behind or against_guide) with its index, which makes the move
// backward; else forward when every crossing is forward; else held. One crossing gives its own role.
struct MoveRole {
    SideRole role = SideRole::held;
    std::size_t crossing = 0;  // the crossing that decided a backward role
};
MoveRole move_role(const std::vector<SideRole>& roles);

}  // namespace pkc
