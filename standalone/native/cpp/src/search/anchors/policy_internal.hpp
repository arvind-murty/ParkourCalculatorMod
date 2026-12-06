// File-local parts of policy.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

Objective direction_objective(double x, double z);  // the objective of moving along the unit direction (x, z)
GuidePoint nearest(const std::vector<NumBox>& cover, const GuidePoint& point);  // the cover's point nearest to `point`

}  // namespace pkc
