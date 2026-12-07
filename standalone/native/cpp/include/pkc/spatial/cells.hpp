// Box helpers.
#pragma once

#include <array>
#include <vector>

namespace pkc {

using NumBox = std::array<double, 6>;  // minX, minY, minZ, maxX, maxY, maxZ
using Rect = std::array<double, 4>;    // (u_lo, v_lo, u_hi, v_hi) on one plane

// Subtract open obstacle from box; optionally keep shared boundaries.
std::vector<NumBox> subtract_open(const NumBox& box, const NumBox& obstacle, bool boundaries = false);

}  // namespace pkc
