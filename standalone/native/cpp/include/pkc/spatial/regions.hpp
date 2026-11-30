// Planar covers and geometry keys.
#pragma once

#include <cstdint>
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

// A connected support surface of one owner at one height.
struct SupportComponent {
    std::string key, owner;
    Num height;
    std::vector<NumBox> cover;
    std::vector<std::int64_t> cells, solids;
    std::vector<std::int64_t> patches;  // indices into the decomposition's contacts
};

// The support components of a decomposition, sorted by key.
std::vector<SupportComponent> support_components(const Decomposition& decomposition);

struct GeometryRegion {
    std::string key, kind;  // kind: air_volume (one cell) or support_surface (one support component)
    std::vector<NumBox> cover;
    std::vector<std::int64_t> cells;
    std::vector<std::string> owners;
    std::vector<std::int64_t> solids;
    Value predicate;          // null: no region carries a predicate
    std::string transit_key;  // empty for a support surface
};

struct GeometryTransition {
    std::string key, source, target, kind;  // kind: open_portal, support_arrival or support_departure
    std::vector<NumBox> cover;
    std::vector<std::int64_t> portals, patches;
    std::vector<std::string> movement_families;
    std::string capability = "not_ruled_out", evidence = "geometry_only";
};

// The geometry graph over a decomposition's cells and support components; `context` keys its whole content.
struct GeometryGraph {
    std::vector<GeometryRegion> regions;
    std::vector<GeometryTransition> transitions;
    std::vector<std::string> starts, goals;
    std::string context;
};

// `task_goal` may be null.
GeometryGraph build_geometry_graph(const Scene& scene, const Decomposition& decomposition,
                                   const std::vector<SupportComponent>& supports, const Value& task_goal);

Value to_value(const SupportComponent& component);
Value to_value(const GeometryRegion& region);
Value to_value(const GeometryTransition& transition);

}  // namespace pkc
