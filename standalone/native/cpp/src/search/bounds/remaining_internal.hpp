// File-local parts of remaining.cpp that the C++ tests reach.
#pragma once

#include <string>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

// The flight bound's state covers of guide `name`, each cover as six floats.
std::vector<std::vector<double>> state_covers(const Value& guides_value, const std::string& name, const Value& motion);

}  // namespace pkc
