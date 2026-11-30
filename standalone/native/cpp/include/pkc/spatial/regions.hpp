// Planar covers and geometry keys.
#pragma once

#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/value.hpp"

namespace pkc {

// geometry_key(value): SHA-256 of the compact sorted-key JSON.
std::string geometry_key(const Value& value);

// canonical_cover(boxes): the canonical closed X/Z union of the boxes that are not
// thin, on one horizontal plane.
std::vector<NumBox> canonical_cover(const std::vector<NumBox>& boxes);

// support_components(decomposition) on decompose()'s rows, as
// [[key, owner, height, cover, cells, solids, patches], ...].
Value support_components(const Value& decomposition);

// The geometry graph of decompose() and
// support_components() rows, as {regions: [[key, kind, cover, cells, owners, solids,
// transit_key]], transitions: [[key, source, target, kind, cover, portals, patches,
// movement_families]], starts, goals, context}. `task_goal` may be null.
Value build_geometry_graph(const Scene& scene, const Value& decomposition, const Value& supports, const Value& task_goal);

}  // namespace pkc
