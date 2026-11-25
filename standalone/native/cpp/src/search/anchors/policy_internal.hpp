// File-local parts of policy.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

Value direction_objective(double x, double z);  // spatial/checkpoints.direction_objective((x, z)) for a unit direction
Value nearest(const Array& cover, const Value& point_value);  // spatial/anchor_guides.nearest(cover, point)

}  // namespace pkc
