// tests/support/cell_geometry and the box conversions of the spatial tests.
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"
#include "support/values.hpp"

namespace pkc::test {

Value scene_for(const Array& solids, const Value& bounds = json("[-5, -5, -5, 6, 6, 6]"));  // cell_geometry.scene_for
Value decomposed(const Value& scene);  // spatial/cells.decompose(scene, max_cells=20000, refine_support=True)
NumBox box_of(const Value& row);       // a six-number row as a box
Value value_of(const NumBox& box);     // the box as a six-number row
bool contains_point(const NumBox& box, const std::array<double, 3>& point);  // spatial/cells.contains(box, point)

struct Cell {
    NumBox bounds;
    int dimension;
};
std::vector<Cell> cells(const Value& d);  // d['cells'] as (bounds, dimension)
// tests/support/cell_geometry.locate: the ids of the cells containing the point.
std::vector<std::size_t> locate(const Value& d, const std::array<double, 3>& point);

}  // namespace pkc::test
