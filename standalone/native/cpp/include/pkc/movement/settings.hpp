// The declared movement domain settings.
#pragma once

#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The movement generators' names, in registration order.
inline const std::vector<std::string> kMovementTypes = {"ceiling", "stepping", "normal", "ladder_climb", "ladder_fall"};

// The scene's movement settings, `registered` naming the known generators; invalid settings throw
// std::invalid_argument.
Value movement_settings(const Scene& scene, const std::vector<std::string>& registered = kMovementTypes);

}  // namespace pkc
