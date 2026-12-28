// Finite-scene collision replay.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/value.hpp"
#include "pkc/work.hpp"

namespace pkc {

// A replay to check on a collision scene: the expected X/Y/Z position of each state, the movement each tick requests,
// the expected ground of each state and the contacts the plan expects. The full replay adds the sneak and ladder
// inputs, the velocity after each tick and the friction that produced it.
struct SceneCheckRequest {
    std::vector<std::array<double, 3>> positions, movement;
    std::vector<bool> expected_ground;
    std::vector<SceneContact> contacts;
    std::optional<std::vector<bool>> sneak, ladder_ticks;
    std::optional<std::vector<std::array<double, 3>>> velocities;
    std::optional<std::vector<double>> friction;
};

// A clip the replay hit: the face of the table that stopped the move, its cover rectangle holding the stop, the axis
// and direction of the move and the feet point where it stopped.
struct SceneClip {
    std::string face;
    std::int64_t rectangle = 0, axis = 0, direction = 0;
    std::array<double, 3> position{};
};

// A scene check's verdict: feasible over `ticks`, or the tick and reason it failed with the replay's errors and last
// clips. A geometry check adds the first clip's face, rectangle, axis, direction and position.
enum class SceneCheckReason {
    initial_ladder_membership,
    ladder_cap_contract,
    scene_collision,
    scene_query,
    takeoff_ceiling,  // a low ceiling over a step's take-off (takeoff_ceiling, search/repair), not a replay result
    unplanned_step,
    missing_floor  // a grounded tick that starts where its top has no floor (missing_floor, search/repair), not a replay result
};

struct SceneCheck {
    bool feasible = false;
    std::optional<std::int64_t> tick, ticks;
    std::optional<SceneCheckReason> reason;
    std::optional<std::string> message;
    std::optional<double> position_error;
    std::optional<bool> contact_mismatch, occupancy_mismatch;
    std::optional<double> velocity_error;
    std::optional<std::array<double, 3>> actual_position;
    std::optional<std::vector<SceneClip>> clips;
    std::optional<std::string> face;
    std::optional<std::int64_t> rectangle, axis, direction;
    std::optional<std::array<double, 3>> position;
    // A feasible check whose side clip (the fields above) waits for the next movement: the last face the program
    // stands on at or before the end of the hit's jump (SwitchWindow::after). The replay stopped there, so the ticks
    // after it are checked by the next movement's solve.
    std::optional<std::string> deferred;
};

// A replay that can't begin: the player starts inside a solid, or grounded with no top under them.
struct StartHasNoPlace : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// The replay of `request` on `scene`, colliding with `geometry`'s face table (built from the scene's solids);
// `seconds` is the budget left when the call starts. Invalid requests throw std::invalid_argument, StartHasNoPlace among
// them.
SceneCheck check_scene(const SceneGeometry& geometry, const CollisionScene& scene, const SceneCheckRequest& request,
                       std::optional<double> seconds);
// The answer to one `sceneCheck` bridge message on the face table of its scene's solids.
Value check_scene(const SceneGeometry& geometry, const Value& request, std::optional<double> seconds);
Value to_value(const SceneCheck& check);

}  // namespace pkc
