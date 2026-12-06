// File-local parts of envelopes.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

inline constexpr std::int64_t kParentWindow = 10;  // ticks before the parent's end its envelopes reach back

// The cumulative travel radius after each tick (0 first) from `speed`, each tick's move padded by `margin`.
std::vector<double> travel_radii(double speed, const std::vector<double>& magnitudes,
                                 const std::vector<double>& frictions, double margin);

}  // namespace pkc
