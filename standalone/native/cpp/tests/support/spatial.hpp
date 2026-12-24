// The scenes, box conversions and face lookups of the spatial tests.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"
#include "support/values.hpp"

namespace pkc::test {

// A scene of `solids` within `bounds`, one support per solid on its top, named by its index.
Scene scene_for(const Array& solids, const Value& bounds = json("[-5, -5, -5, 6, 6, 6]"));
NumBox box_of(const Value& row);       // a six-number row as a box
std::vector<NumBox> boxes_of(const Value& rows);
Value value_of(const NumBox& box);     // the box as a six-number row
bool contains_point(const NumBox& box, const std::array<double, 3>& point);
// The faces of `geometry`'s table in one direction with the solid among their members: the tests name faces by block.
std::vector<const Face*> faces_of(const SceneGeometry& geometry, std::int64_t solid, int axis, std::int64_t sign);
// The face table of `solids`, naming the blocks "b0", "b1", ... in order.
SceneGeometry named(const Value& solids);
// A side bound as text, e.g. "X >= 1.3000".
std::string bound_text(const SideBound& b);
// A way's bounds as text, sorted (their order is not a decision).
std::vector<std::string> way_text(const FaceSide& way);
// Every layout of a 3 x 2 grid of unit cells (x 0..3, z 0..2), each empty or one of `kinds` (a block's [y0, y1]), as
// the solids' JSON rows; the empty layout is left out.
std::vector<std::string> grid_layouts(const std::vector<std::array<int, 2>>& kinds);

}  // namespace pkc::test
