// Scene geometry.
#pragma once

#include <array>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The scene with derived collision supports and a validated collisionScene. An
// invalid scene throws std::invalid_argument.
Value normalize_geometry(const Value& scene);

// First and last player centre strictly
// overlapping [lo, hi] on one axis.
std::pair<double, double> support_center_interval(double lo, double hi);

// Each route face's player-centre footprint [minX, maxX, minZ, maxZ]: its centre bounds as given, else the centres
// whose body overlaps its collision bounds.
std::vector<Region> route_footprints(const std::vector<RouteFace>& faces);
// The same for a bridge `footprints` message's blocks; a `standingFootprints` message (`standing`) uses each block's
// standing bounds instead, when it has them.
Value route_footprints(const Value& blocks, bool standing);

// A collision box as the player-feet region that touches it.
std::array<double, 6> expanded_box(const Box& box);
// Whether two boxes have the same bounds, by value.
bool same_box(const Box& a, const Box& b);

}  // namespace pkc
