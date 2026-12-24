// File-local parts of policy.cpp that the C++ tests reach.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

Objective direction_objective(double x, double z);  // the objective of moving along the unit direction (x, z)

}  // namespace pkc
