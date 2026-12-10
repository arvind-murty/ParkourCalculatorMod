// Pieces of service.cpp that the C++ tests reach.
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The regions (player space) a run-off from `cut` first lands on: a landing or step contact's, or a flight case's
// landing's (heuristics/stepping); none when it lands on none.
std::vector<Region> landing_regions(const SceneGeometry& geometry, const Program& program, std::int64_t cut);

}  // namespace pkc
