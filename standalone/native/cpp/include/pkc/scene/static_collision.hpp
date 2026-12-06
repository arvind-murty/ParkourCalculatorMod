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

// A clip the replay hit: the solid's box and the axis it blocked.
struct SceneClip {
    Box box{};
    std::int64_t axis = 0;
};

// A scene check's verdict: feasible over `ticks`, or the tick and reason it failed with the replay's errors and last
// clips. A geometry check adds the first clip's solid and axis.
enum class SceneCheckReason {
    initial_ladder_membership,
    ladder_cap_contract,
    scene_collision,
    scene_query,
    unplanned_step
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
    std::optional<std::int64_t> solid_index, axis;
};

// The replay of `request` on `scene`; `seconds` is the budget left when the call starts. Invalid requests throw
// std::invalid_argument.
SceneCheck check_scene(const CollisionScene& scene, const SceneCheckRequest& request, std::optional<double> seconds);
// The answer to one `sceneCheck` bridge message.
Value check_scene(const Value& request, std::optional<double> seconds);
Value to_value(const SceneCheck& check);

}  // namespace pkc
