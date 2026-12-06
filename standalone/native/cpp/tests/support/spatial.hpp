// tests/support/cell_geometry and the box conversions of the spatial tests.
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"
#include "support/values.hpp"

namespace pkc::test {

// A scene of `solids` within `bounds`, one support per solid on its top, named by its index.
Scene scene_for(const Array& solids, const Value& bounds = json("[-5, -5, -5, 6, 6, 6]"));
Decomposition decomposed(const Scene& scene);  // decompose with 20000 cells and refined supports
NumBox box_of(const Value& row);       // a six-number row as a box
std::vector<NumBox> boxes_of(const Value& rows);
Value value_of(const NumBox& box);     // the box as a six-number row
bool contains_point(const NumBox& box, const std::array<double, 3>& point);
// The faces of `geometry`'s table in one direction with the solid among their members: the tests name faces by block.
std::vector<const Face*> faces_of(const SceneGeometry& geometry, std::int64_t solid, int axis, std::int64_t sign);

struct Cell {
    NumBox bounds{};
    int dimension;
};
std::vector<Cell> cells(const Decomposition& d);  // the decomposition's cells as (bounds, dimension)
// The ids of the cells containing the point.
std::vector<std::size_t> locate(const Decomposition& d, const std::array<double, 3>& point);

}  // namespace pkc::test
