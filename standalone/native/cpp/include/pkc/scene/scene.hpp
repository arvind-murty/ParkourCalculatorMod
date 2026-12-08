// The prepared block scene (prepare_scene's output) that every search stage reads.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/ladder/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

class SceneGeometry;  // spatial/surfaces.hpp

using BlockCell = std::array<std::int64_t, 3>;  // integer block coordinates

// A candidate support: a rectangle on top of a block. In collision_boxes scenes each one is the top of its block's one
// collision solid.
struct Support {
    std::string id;
    std::optional<std::int64_t> solid_index;
    Region bounds{};  // minX, maxX, minZ, maxZ
    double top{};
};

struct CollisionScene {
    std::int64_t version = 1;
    std::string profile;
    Box bounds{};
    std::vector<Box> solids;
    double step_height{};
    std::optional<std::vector<BlockCell>> ladders;
};

struct SceneInitial {
    std::array<double, 3> position{}, velocity{};
    double yaw{};
    std::optional<bool> on_ground, previous_horizontal_collision;  // a support_planes scene's resume state
};

struct InputPolicy {
    double forward{}, strafe{};
    bool sprint = true, incoming_sprint = false, force45 = true;
};

enum class ObjectiveSense { maximize, minimize };

struct Objective {
    Axis axis = Axis::x;  // X or Z
    ObjectiveSense sense = ObjectiveSense::maximize;
    std::optional<double> custom_yaw;  // a guide objective scores the position along this facing instead of the axis
    std::optional<double> coast;       // a guide objective scores position + coast * velocity (needs custom_yaw)
};

// A scene's declared movement search: the limits and generator types it sets; movement_settings checks them and fills
// in the rest.
struct MovementSearch {
    std::optional<std::int64_t> max_inputs, max_prefixes, max_queued_prefixes, max_choices_per_type, max_interactions,
        max_entry_inputs, expansions_per_proposal;
    std::optional<std::vector<MovementType>> types;
};

enum class SceneModel { collision_boxes, coplanar_support_planes, support_planes };

struct Scene {
    std::int64_t version = 1;
    SceneModel scene_model = SceneModel::support_planes;
    std::optional<Box> geometry_bounds;
    SceneInitial initial;
    std::string start_block, goal_block;
    // A frame's or a transfer's start and goal faces; unset, the start and goal blocks' tops.
    std::optional<std::string> start_face, goal_face;
    std::vector<Support> blocks;  // the start block first
    InputPolicy inputs;
    Objective objective;
    std::int64_t max_jumps = 0, max_prefixes = 0, max_queued_prefixes = 0, max_run_ticks_per_jump = 0,
                 max_total_run_ticks = 0, max_flight_inputs = 0;
    bool stair_boost = true;
    // Set in every collision_boxes scene.
    std::optional<CollisionScene> collision_scene;
    std::optional<std::int64_t> max_wall_hits, max_wall_hit_candidates, max_contact_combinations,
        max_stepping_profiles, max_combined_events;
    std::optional<bool> ceiling_hits;
    std::optional<std::vector<BlockCell>> climbable_cells;
    std::optional<LadderSettings> ladder_search;
    std::optional<MovementSearch> movement_search;
    // The face table of a collision_boxes scene, built once when the scene is decoded (build_scene_geometry); copies
    // share it. Not part of the scene's JSON.
    std::shared_ptr<const SceneGeometry> geometry;
};

// A prepared scene's JSON, strictly: unknown keys and wrong types throw std::invalid_argument naming the path. A
// collision_boxes scene gets its face table.
Scene scene_from_value(const Value& value);
Value to_value(const Scene& scene);
Value to_value(const Support& support);
Value to_value(const CollisionScene& collision);
Value to_value(const SceneInitial& initial);
Value to_value(const InputPolicy& inputs);
Value to_value(const Objective& objective);
Value to_value(const Box& box);

// The scene's JSON without movementSearch, for identities that hash the movement settings on their own.
Value scene_without_search(Scene scene);

// The support named `id`; throws std::invalid_argument when the scene has none.
const Support& support_named(const Scene& scene, const std::string& id);

// The player centres standing on `support`: its bounds widened by half the player's width.
Region center_bounds(const Support& support);

// Whether a player centred at (x, z) overlaps `support`.
bool supports(const Support& support, double x, double z);

}  // namespace pkc
