// Box helpers, including a cover's nearest point and nearest set.
#pragma once

#include <array>
#include <vector>

namespace pkc {

using NumBox = std::array<double, 6>;  // minX, minY, minZ, maxX, maxY, maxZ
using Rect = std::array<double, 4>;    // (u_lo, v_lo, u_hi, v_hi) on one plane

// Subtract open obstacle from box; optionally keep shared boundaries.
std::vector<NumBox> subtract_open(const NumBox& box, const NumBox& obstacle, bool boundaries = false);

// The closed pieces of `a` outside `b`: `a` itself when they do not overlap, none when `b` covers it.
std::vector<Rect> outside(const Rect& a, const Rect& b);

NumBox point_box(const std::array<double, 3>& p);  // p = (x, y, z)
// The cover's point nearest `point`; a tie keeps the smaller point, then the first.
std::array<double, 3> nearest(const std::vector<NumBox>& cover, const std::array<double, 3>& point);
// The part of `region` nearest `target`: per box pair and axis, the box's overlap with the target box, else its end
// nearest it; the union of the pieces at the least distance, merged where they touch along one axis.
std::vector<NumBox> nearest_set(const std::vector<NumBox>& region, const std::vector<NumBox>& target);
// The union of `pieces` without a piece inside another, and with pieces that continue one another along one axis
// joined.
std::vector<NumBox> merged(std::vector<NumBox> pieces);

}  // namespace pkc
