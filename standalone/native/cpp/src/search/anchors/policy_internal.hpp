// File-local parts of policy.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

Objective direction_objective(double x, double z);  // the objective of moving along the unit direction (x, z)
GuidePoint nearest(const std::vector<NumBox>& cover, const GuidePoint& point);  // the cover's point nearest to `point`
// The part of `region` nearest `target`: per box pair and axis, the box's overlap with the target box, else its end
// nearest it; the union of the pieces at the least distance, merged where they touch along one axis.
std::vector<NumBox> nearest_set(const std::vector<NumBox>& region, const std::vector<NumBox>& target);

}  // namespace pkc
