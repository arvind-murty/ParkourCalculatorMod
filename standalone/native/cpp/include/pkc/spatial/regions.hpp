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
    double height{};
    std::vector<NumBox> cover;
    std::vector<std::int64_t> cells, solids;
    std::vector<std::int64_t> patches;  // indices into the decomposition's contacts
};

// The support components of a decomposition, sorted by key.
std::vector<SupportComponent> support_components(const Decomposition& decomposition);

enum class GeometryRegionKind { air_volume, support_surface };
enum class GeometryTransitionKind { open_portal, support_arrival, support_departure };
enum class GoalKind { landing };

struct GeometryRegion {
    std::string key;
    GeometryRegionKind kind = GeometryRegionKind::air_volume;
    std::vector<NumBox> cover;
    std::vector<std::int64_t> cells;
    std::vector<std::string> owners;
    std::vector<std::int64_t> solids;
    std::string transit_key;  // empty for a support surface
};

struct GeometryTransition {
    std::string key, source, target;
    GeometryTransitionKind kind = GeometryTransitionKind::open_portal;
    std::vector<NumBox> cover;
    std::vector<std::int64_t> portals, patches;
    std::vector<MovementType> movement_families;
    std::string capability = "not_ruled_out", evidence = "geometry_only";
};

// The geometry graph over a decomposition's cells and support components; `context` keys its whole content.
struct GeometryGraph {
    std::vector<GeometryRegion> regions;
    std::vector<GeometryTransition> transitions;
    std::vector<std::string> starts, goals;
    std::string context;
};

// A landing goal: its block, the blocks of its physical support that also count, and the surface it names, if any.
struct GoalSpec {
    GoalKind kind = GoalKind::landing;
    std::string block;
    std::optional<std::vector<std::string>> blocks;
    std::optional<std::string> surface;

    // The blocks a landing may end on: `blocks`, else `block`.
    std::vector<std::string> landing_blocks() const { return blocks ? *blocks : std::vector<std::string>{block}; }
};

// `task_goal` may be null: the scene's goal block.
GeometryGraph build_geometry_graph(const Scene& scene, const Decomposition& decomposition,
                                   const std::vector<SupportComponent>& supports,
                                   const std::optional<GoalSpec>& task_goal);

Value to_value(const SupportComponent& component);
Value to_value(const GeometryRegion& region);
Value to_value(const GeometryTransition& transition);

}  // namespace pkc
