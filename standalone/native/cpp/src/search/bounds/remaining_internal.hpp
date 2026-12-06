// File-local parts of remaining.cpp that the C++ tests reach.
#pragma once

#include <string>
#include <vector>

#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/bounds/remaining.hpp"

namespace pkc {

// The flight bound's state covers of guide `name`, each cover as six floats.
std::vector<std::vector<double>> state_covers(const GuidePlan& guides, const std::string& name,
                                              const MotionBound& motion);

}  // namespace pkc
