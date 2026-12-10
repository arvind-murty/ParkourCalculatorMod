// O12: which side of a step or slab boost entered from several sides is the forward one.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// Whether the decision point already satisfies the side's entry row: that side is forward, the others only gain
// distance (movement/generation.cpp side_variants).
bool forward_side(const ConstraintRow& row, const std::vector<double>& point);

}  // namespace pkc
