// Scene geometry.
#pragma once

#include <array>
#include <utility>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The scene with derived collision supports and a validated collisionScene. An
// invalid scene throws std::invalid_argument.
Value normalize_geometry(const Value& scene);

// support_center_interval(lo, hi): first and last player centre strictly
// overlapping [lo, hi] on one axis.
std::pair<double, double> support_center_interval(double lo, double hi);

// route_footprints(blocks, standing): bridge footprints [minX, maxX, minZ, maxZ].
Value route_footprints(const Value& blocks, bool standing);

// expanded_box(box): a collision box as the player-feet region that touches it.
std::array<Num, 6> expanded_box(const Box& box);
// Whether two boxes have the same bounds, by value.
bool same_box(const Box& a, const Box& b);

}  // namespace pkc
