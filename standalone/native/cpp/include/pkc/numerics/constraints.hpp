// Equivalent numerical rows.
#pragma once

#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct ReducedWalls {
    std::vector<ConstraintRow> walls;  // one representative per equivalent row, in first-seen order
    Value audit;                       // {original, retained, representatives, sourceIndices}
};

ReducedWalls reduce_walls(const std::vector<ConstraintRow>& walls);

}  // namespace pkc
