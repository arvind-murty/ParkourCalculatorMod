// File-local parts of policy.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

Value direction_objective(double x, double z);  // the objective of moving along the unit direction (x, z)
Value nearest(const Array& cover, const Value& point_value);  // the cover's point nearest to `point`

}  // namespace pkc
