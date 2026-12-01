// Equivalent numerical rows.
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// How reduce_walls merged equivalent rows: the row counts before and after, and each kept row's index with the indices
// of the rows it stands for.
struct WallReduction {
    std::int64_t original = 0, retained = 0;
    std::vector<std::int64_t> representatives;
    std::vector<std::vector<std::int64_t>> source_indices;
};

struct ReducedWalls {
    std::vector<ConstraintRow> walls;  // one representative per equivalent row, in first-seen order
    WallReduction audit;
};

ReducedWalls reduce_walls(const std::vector<ConstraintRow>& walls);

}  // namespace pkc
