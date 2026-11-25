// File-local parts of envelopes.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kParentWindow = 10;  // intervals.PARENT_WINDOW

// reachability/intervals.travel_radii(speed, magnitudes, frictions, margin=margin).
std::vector<double> travel_radii(double speed, const Array& magnitudes, const Array& frictions, double margin);

}  // namespace pkc
